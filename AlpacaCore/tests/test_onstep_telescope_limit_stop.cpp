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

// OnStep motion that the mount stops at a limit: what Slewing, AtPark and AtHome raise and what is not sent (issue
// #2296).

#include <alpacacore/telescope_driver.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/logging.h>

#include <atomic>
#include <chrono>
#include <cstdio>
#include <string>
#include <utility>
#include <vector>

#include "catch2_compat.h"
#include "driver_rig.h"
#include "onstep_log_probes.h"
#include "onstep_telescope_rig.h"

namespace {

using alpacacore::test::thrown_by;
using alpacacore::test::onstep_telescope::connect_paused;
using alpacacore::test::onstep_telescope::connect_rates;
using alpacacore::test::onstep_telescope::contains;
using alpacacore::test::onstep_telescope::goto_started;
using alpacacore::test::onstep_telescope::kEastStatus;
using alpacacore::test::onstep_telescope::kThirdOfAnHour;
using alpacacore::test::onstep_telescope::kWestStatus;
using alpacacore::test::onstep_telescope::LevelCounter;
using alpacacore::test::onstep_telescope::LineCount;
using alpacacore::test::onstep_telescope::lose_and_relink;
using alpacacore::test::onstep_telescope::place;
using alpacacore::test::onstep_telescope::Rig;
using alpacacore::test::onstep_telescope::set_pier;
using alpacacore::test::onstep_telescope::show;
using alpacacore::test::onstep_telescope::synchronous_slew;
using std::chrono::milliseconds;
using std::chrono::seconds;

}  // namespace

// #2296: OnStepX stops a GOTO that crosses a limit (Limits::poll() -> stop(): goTo.abort(), tracking off) and says
// why only in the :GU# general error, the last character ('0' + code). The frame that ends a GOTO the driver started
// with a stop code, away from its target, fails the slew: Slewing throws until the next motion command, and the #1230
// tracking restore is not sent (OnStepX does not limit-check :Te#, so tracking would carry the mount further past the
// limit). The fake's position, 12 h +45, is far from the 2 h +20 target.
TEST_CASE("OnStep limit stop - a GOTO the mount stops at a limit fails Slewing and gets no tracking restore",
          "[onstep][telescope][snapshot][limit-stop]") {
    Rig rig;
    rig.mount->hash_acks = true;
    SECTION("stopped at the horizon limit (2)") {
        goto_started(rig);
        show(rig, "nNpEW182#");  // the GOTO ended, tracking off
        const auto [code, message] = thrown_by([&] { (void)rig.driver->get_slewing(); });
        CHECK(code == alpacacore::AlpacaError::DriverException);
        CHECK(contains(message, "SlewToCoordinatesAsync"));
        CHECK(contains(message, "horizon limit"));
        CHECK(rig.mount->count(":Te#") == 0);
        CHECK_NOTHROW(rig.driver->get_at_park());  // a slew's failure, not a park's
        show(rig, "nNpEW182#");                    // kept: a later frame neither clears it nor restores
        CHECK(thrown_by([&] { (void)rig.driver->get_slewing(); }).first == alpacacore::AlpacaError::DriverException);
        CHECK(rig.mount->count(":Te#") == 0);
    }
    SECTION("stopped at the meridian limit (7)") {
        goto_started(rig);
        show(rig, "nNpEW187#");
        const auto [code, message] = thrown_by([&] { (void)rig.driver->get_slewing(); });
        CHECK(code == alpacacore::AlpacaError::DriverException);
        CHECK(contains(message, "meridian limit"));
        CHECK(rig.mount->count(":Te#") == 0);
    }
    SECTION("a synchronous SlewToCoordinates stopped at the overhead limit (12, '<') throws") {
        connect_rates(rig);
        show(rig, "NpEW180#");
        std::atomic<int> reads_after_goto{-1};  // -1: the :MS# has not gone out
        rig.mount->set_on_command([&](const std::string& chunk) {
            if (chunk.rfind(":MS", 0) == 0) {
                reads_after_goto = 0;
            } else if (chunk.rfind(":GU", 0) == 0 && reads_after_goto.load() >= 0) {
                rig.mount->set_status(reads_after_goto.fetch_add(1) == 0 ? "npEW180#" : "nNpEW18<#");
            }
        });
        const auto [code, message] = thrown_by([&] { synchronous_slew(rig, 2.0, 20.0); });
        rig.mount->set_on_command(nullptr);
        CHECK(code == alpacacore::AlpacaError::DriverException);
        CHECK(contains(message, "SlewToCoordinates"));
        CHECK(contains(message, "overhead limit"));
        CHECK(rig.mount->count(":Te#") == 0);
    }
    SECTION("OnStepX: a GOTO accepted while the meridian limit already stood ends with the same code (7)") {
        // OnStepX's code is the limits as they stand: past the meridian limit it accepts the GOTO and aborts it on
        // its next limit check (Limits::poll()), so the same code at the end is this GOTO's stop.
        goto_started(rig, "10.23a", "NpEW187#");
        show(rig, "nNpEW187#");
        const auto [code, message] = thrown_by([&] { (void)rig.driver->get_slewing(); });
        CHECK(code == alpacacore::AlpacaError::DriverException);
        CHECK(contains(message, "meridian limit"));
        CHECK(rig.mount->count(":Te#") == 0);
    }
    SECTION("each other stop code names its limit (#2885)") {
        const std::vector<std::pair<char, const char*>> codes = {{'1', "motor or driver fault"},
                                                                 {'3', "limit switch"},
                                                                 {'4', "Dec axis limit"},
                                                                 {'5', "azimuth axis limit"},
                                                                 {'6', "RA axis limit"}};
        for (const auto& [digit, reason] : codes) {
            CAPTURE(reason);
            Rig each;
            each.mount->hash_acks = true;
            goto_started(each);
            show(each, (std::string("nNpEW18") + digit + "#").c_str());
            const auto [code, message] = thrown_by([&] { (void)each.driver->get_slewing(); });
            CHECK(code == alpacacore::AlpacaError::DriverException);
            CHECK(contains(message, reason));
        }
    }
    SECTION("OnStep 4.x: stopped short with a stop code") {
        goto_started(rig, "4.24s");
        show(rig, "nNpEW182#");
        CHECK(thrown_by([&] { (void)rig.driver->get_slewing(); }).first == alpacacore::AlpacaError::DriverException);
        CHECK(rig.mount->count(":ST60") == 0);
    }
}

// The other side of #2296: with no stop code a GOTO lands as before, and with one where the mount ends decides. On
// OnStep 4.x, which latches the code until :Te#, an unpark, a home reset or a reboot (Command.ino initGeneralError(),
// OnStep.ino), a GOTO at its target with a latched code lands. These landings end as before, with the #1230 tracking
// restore.
TEST_CASE("OnStep limit stop - a GOTO that lands with no stop code, or at its target with a 4.x latched code, lands",
          "[onstep][telescope][snapshot][limit-stop]") {
    Rig rig;
    rig.mount->hash_acks = true;
    SECTION("error 0") {
        goto_started(rig);
        show(rig, "nNpEW180#");
        CHECK(rig.mount->count(":Te#") == 1);
    }
    SECTION("a code that is not a stop (10, goto sync)") {
        goto_started(rig);
        show(rig, "nNpEW18:#");
        CHECK(rig.mount->count(":Te#") == 1);
    }
    SECTION("no trailing code characters") {
        goto_started(rig);
        show(rig, "nNpEW#");
        CHECK(rig.mount->count(":Te#") == 1);
    }
    SECTION("OnStep 4.x: at the target with a latched code") {
        goto_started(rig, "4.24s", "NpEW187#");
        rig.mount->set_position(2.0, 20.0);  // landed: the target (a stop code makes the end position decide)
        show(rig, "nNpEW187#");
        CHECK(rig.mount->count(":ST60.164275#") == 1);
    }
    CHECK_NOTHROW(rig.driver->get_slewing());
    CHECK_FALSE(rig.driver->get_slewing());
}

// #2296: a park a limit stops ends unparked (OnStepX Park::requestAborted()) with the stop code, and a park whose
// park-sense check fails shows 'F' (PS_PARK_FAILED; OnStep 4.x ParkFailed); a home a limit stops ends away from home
// with the code. AtPark (a park's) or AtHome (a home's) and Slewing raise it, as they raise a refusal the park_home_
// body kept.
TEST_CASE("OnStep limit stop - a park or home the mount stops, or a park it reports failed, fails AtPark or AtHome",
          "[onstep][telescope][snapshot][limit-stop]") {
    Rig rig;
    connect_rates(rig);
    show(rig, "NpEW180#");
    SECTION("a park stopped at the meridian limit (7)") {
        rig.driver->park();
        REQUIRE(rig.mount->count(":hP#") == 1);
        show(rig, "nNpEW187#");
        const auto [code, message] = thrown_by([&] { (void)rig.driver->get_at_park(); });
        CHECK(code == alpacacore::AlpacaError::DriverException);
        CHECK(contains(message, "Park"));
        CHECK(contains(message, "meridian limit"));
        CHECK(thrown_by([&] { (void)rig.driver->get_slewing(); }).first == alpacacore::AlpacaError::DriverException);
        CHECK_NOTHROW(rig.driver->get_at_home());
    }
    SECTION("a park the mount reports failed ('F')") {
        rig.driver->park();
        show(rig, "nNFEW180#");
        const auto [code, message] = thrown_by([&] { (void)rig.driver->get_at_park(); });
        CHECK(code == alpacacore::AlpacaError::DriverException);
        CHECK(contains(message, "failed"));
    }
    SECTION("a home stopped at a limit switch (3)") {
        rig.driver->find_home();
        show(rig, "nphEW180#");  // the home GOTO runs ('h' with no 'N')
        show(rig, "nNpEW183#");
        const auto [code, message] = thrown_by([&] { (void)rig.driver->get_at_home(); });
        CHECK(code == alpacacore::AlpacaError::DriverException);
        CHECK(contains(message, "FindHome"));
        CHECK(contains(message, "limit switch"));
        CHECK_NOTHROW(rig.driver->get_at_park());
    }
    SECTION("a park that ends parked, with a stop code still set, is done") {
        rig.driver->park();
        show(rig, "nNPEW187#");
        CHECK(rig.driver->get_at_park());
        CHECK_FALSE(rig.driver->get_slewing());
    }
}

// #2296: the mount stops the GOTO at the horizon limit and, before any poll tick reads it, the client calls AbortSlew.
// The abort's own :GU# read is the first to see the end: it must find the stop and send no #1230 tracking restore
// (OnStepX does not limit-check :Te#). The abort is a new motion command, so it drops the failure it found. On OnStep
// 4.x only the watch the abort keeps decides this (the abort's stop-code guard is OnStepX's): a GOTO stopped short gets
// no :ST60.164275#.
TEST_CASE("OnStep limit stop - an AbortSlew that is first to read a GOTO the mount stopped sends no tracking restore",
          "[onstep][telescope][snapshot][limit-stop]") {
    Rig rig;
    SECTION("OnStepX") {
        goto_started(rig);
        rig.mount->set_status("nNpEW182#");  // stopped at the horizon, tracking off; no tick has read it
        rig.driver->abort_slew();
        CHECK(rig.mount->count(":Te#") == 0);
        CHECK_NOTHROW(rig.driver->get_slewing());
        REQUIRE(rig.tick());
        CHECK(rig.mount->count(":Te#") == 0);
        CHECK_NOTHROW(rig.driver->get_slewing());
    }
    SECTION("OnStep 4.x, stopped short") {
        goto_started(rig, "4.24s");
        rig.mount->set_status("nNpEW182#");  // the fake's position is far from the 2 h +20 target
        rig.driver->abort_slew();
        CHECK(rig.mount->count(":ST60") == 0);
        CHECK_NOTHROW(rig.driver->get_slewing());
    }
}

// #2296 with #521, #2406: a relink sends AbortSlew's stops whatever the outage length, so a GOTO is the driver's own
// stop then and its end is not checked; a park, which a relink never stops (#1289), keeps its watch, so a limit stop
// after the relink still fails it.
TEST_CASE("OnStep limit stop - a park a relink leaves running still fails when the mount stops it, a GOTO is stopped",
          "[onstep][telescope][snapshot][limit-stop]") {
    Rig rig;
    rig.mount->hash_acks = true;
    SECTION("a park, relinked while it parks, stopped at the horizon limit (2)") {
        connect_rates(rig);
        show(rig, "NpEW180#");
        rig.driver->park();
        rig.mount->set_status("nIEW180#");  // parking
        lose_and_relink(rig);
        show(rig, "nNpEW182#");
        const auto [code, message] = thrown_by([&] { (void)rig.driver->get_at_park(); });
        CHECK(code == alpacacore::AlpacaError::DriverException);
        CHECK(contains(message, "horizon limit"));
    }
    SECTION("a park, relinked while it parks, that the mount reports failed ('F')") {
        connect_rates(rig);
        show(rig, "NpEW180#");
        rig.driver->park();
        rig.mount->set_status("nIEW180#");
        lose_and_relink(rig);
        CHECK(rig.mount->count(":Q") == 0);
        show(rig, "nNFEW180#");
        CHECK(thrown_by([&] { (void)rig.driver->get_at_park(); }).first == alpacacore::AlpacaError::DriverException);
    }
    SECTION("a GOTO the relink stops is not checked") {
        goto_started(rig);
        rig.mount->set_status("npEW180#");
        lose_and_relink(rig);
        REQUIRE(rig.mount->count(":Q#") == 1);  // the #521 stops
        show(rig, "nNpEW187#");
        CHECK_NOTHROW(rig.driver->get_slewing());
        CHECK(rig.mount->count(":Te#") == 0);
    }
    // Item 9: the relink stops a GOTO but leaves a park running (#1289), so the park's watch carries over. Its bound
    // still runs from the Park command (the outage counts: it is part of the park's time).
    SECTION("a park the relink leaves running") {
        connect_rates(rig);
        show(rig, "NpEW180#");
        rig.driver->park();
        const auto parked_at = rig.clock.now();
        rig.mount->set_status("nIEW180#");
        lose_and_relink(rig);
        REQUIRE(rig.mount->count(":Q") == 0);
        SECTION("ends parked") {
            show(rig, "nNPEW180#");
            CHECK(rig.driver->get_at_park());
        }
        SECTION("ends with a stop code") {
            show(rig, "nNpEW187#");
            const auto [code, message] = thrown_by([&] { (void)rig.driver->get_at_park(); });
            CHECK(code == alpacacore::AlpacaError::DriverException);
            CHECK(contains(message, "meridian limit"));
        }
        SECTION("ends without parking and without a code") {
            show(rig, "nNpEW180#");
            CHECK(contains(thrown_by([&] { (void)rig.driver->get_at_park(); }).second,
                           "the mount ended the park without parking"));
        }
        SECTION("never ends: the bound runs from the Park command") {
            rig.clock.advance(std::chrono::minutes(20) - (rig.clock.now() - parked_at) - milliseconds(1));
            show(rig, "nIEW180#");
            CHECK_NOTHROW(rig.driver->get_at_park());
            rig.clock.advance(milliseconds(1));
            CHECK(contains(thrown_by([&] { (void)rig.driver->get_at_park(); }).second,
                           "did not finish the park within 20 minutes"));
        }
    }
}

// Item 7 (#2296): OnStepX writes the limits as they stand, so a GOTO that lands close to a limit and then tracks
// across it shows the stop code in its first end frame. Where the mount is decides: at the target it landed (no
// failure; tracking is not restarted past the limit), away from it the GOTO stopped short.
TEST_CASE("OnStep limit stop - an OnStepX GOTO whose end frame shows a stop code is judged by where it ends",
          "[onstep][telescope][snapshot][limit-stop]") {
    Rig rig;
    goto_started(rig);
    SECTION("at the target: landed, then the limit stopped tracking") {
        rig.mount->set_position(2.0, 20.0);
        show(rig, "nNpEW187#");
        CHECK_NOTHROW(rig.driver->get_slewing());
        CHECK_FALSE(rig.driver->get_slewing());
        CHECK(rig.mount->count(":Te#") == 0);
    }
    SECTION("away from the target: stopped short") {
        rig.mount->set_position(2.5, 20.0);  // 7 degrees short in RA
        show(rig, "nNpEW187#");
        CHECK(contains(thrown_by([&] { (void)rig.driver->get_slewing(); }).second, "meridian limit"));
        CHECK(rig.mount->count(":Te#") == 0);
    }
}

// Item 4 (#2296): OnStep 4.x latches the code until :Te#, an unpark, a home reset or a reboot, so the end frame of a
// GOTO can carry a code a limit stop then writes again, or an older stop's. Where the mount ends decides; a 4.x landing
// keeps its #1230 restore (4.x re-checks its limits on every pass and stops tracking again past one).
TEST_CASE("OnStep limit stop - an OnStep 4.x GOTO whose end frame shows a latched stop code is judged by where it ends",
          "[onstep][telescope][snapshot][limit-stop]") {
    Rig rig;
    goto_started(rig, "4.24s", "NpEW187#");
    SECTION("stopped short by the same code") {
        show(rig, "nNpEW187#");  // the fake's position, 12 h +45, is far from the 2 h +20 target
        CHECK(contains(thrown_by([&] { (void)rig.driver->get_slewing(); }).second, "meridian limit"));
        CHECK(rig.mount->count(":ST60") == 0);
    }
    SECTION("landed with the latched code") {
        rig.mount->set_position(2.0, 20.0);
        show(rig, "nNpEW187#");
        CHECK_NOTHROW(rig.driver->get_slewing());
        CHECK(rig.mount->count(":ST60.164275#") == 1);
    }
}

// Review round 2, item 1 (#2296): an Alt/Az slew runs with Tracking off, and both firmwares then hold the target's hour
// angle, so the RA the mount reports at the end has moved on by the sidereal time since the command. A 4.x code
// latched before it (:ST60.164275# does not clear it, only :Te# does) must not fail a slow Alt/Az slew that sits at the
// requested Alt/Az.
TEST_CASE("OnStep limit stop - a slow Alt/Az slew with a latched 4.x code lands at the requested Alt/Az",
          "[onstep][telescope][snapshot][limit-stop]") {
    Rig rig;
    connect_rates(rig, "4.24s");
    show(rig, "nNpEW182#");  // Tracking off, horizon code 2 latched
    rig.mount->clear_log();
    rig.driver->slew_to_alt_az_async(40.0, 0.0);
    double ra = 0.0;
    double dec = 0.0;
    for (const auto& command : rig.mount->commands()) {
        int h = 0;
        int m = 0;
        int sec = 0;
        char sign = '+';
        if (std::sscanf(command.c_str(), ":Sr%d:%d:%d#", &h, &m, &sec) == 3) ra = h + m / 60.0 + sec / 3600.0;
        if (std::sscanf(command.c_str(), ":Sd%c%d*%d:%d#", &sign, &h, &m, &sec) == 4) {
            dec = (sign == '-' ? -1.0 : 1.0) * (h + m / 60.0 + sec / 3600.0);
        }
    }
    REQUIRE(ra != 0.0);
    rig.clock.advance(std::chrono::minutes(6));  // a slow slew
    // At the requested Alt/Az: the RA has moved on by 6 sidereal minutes (1.5 degrees of RA).
    rig.mount->set_position(ra + 6.0 * 1.00273790935 / 60.0, dec);
    show(rig, "nNpEW182#");
    CHECK_NOTHROW(rig.driver->get_slewing());
    CHECK_FALSE(rig.driver->get_slewing());
}

// Review round 2, item 2 (#2296): OnStepX stops a GOTO at a limit through goTo.abort(), so its GOTO flag stays set
// while it brakes and tracking is already off. An AbortSlew whose :GU# reads that frame sends no tracking restore.
TEST_CASE("OnStep limit stop - an AbortSlew that reads a limit stop still braking sends no tracking restore",
          "[onstep][telescope][snapshot][limit-stop]") {
    Rig rig;
    goto_started(rig);
    rig.mount->set_status("npEW182#");  // GOTO still braking, not tracking, horizon code 2
    rig.driver->abort_slew();
    CHECK(rig.mount->count(":Te#") == 0);
    CHECK_NOTHROW(rig.driver->get_slewing());
}

// Review round 2, item 3 (#2296): a stop code at the end of a GOTO whose position cannot be read is a stop, never a
// landing: the synchronous slew throws instead of returning success, and sends no tracking restore.
TEST_CASE("OnStep limit stop - a synchronous slew whose stop code comes with an unreadable position fails",
          "[onstep][telescope][snapshot][limit-stop]") {
    Rig rig;
    connect_rates(rig);
    show(rig, "NpEW180#");
    std::atomic<int> stage{-1};  // -1: the :MS# has not gone out
    rig.mount->set_on_command([&](const std::string& chunk) {
        if (chunk.rfind(":MS", 0) == 0) {
            stage = 0;
        } else if (chunk.rfind(":GU", 0) == 0 && stage.load() == 0) {
            rig.mount->set_status("npEW180#");  // the GOTO runs
            stage = 1;
        } else if (chunk.rfind(":GU", 0) == 0 && stage.load() == 1) {
            rig.mount->set_status("nNpEW182#");  // it ends with a stop code
            rig.mount->garble_position = true;   // and the position read that follows fails, once
            stage = 2;
        } else if (stage.load() == 2 && chunk.rfind(":GRa", 0) != 0) {
            rig.mount->garble_position = false;
            stage = 3;
        }
    });
    const auto [code, message] = thrown_by([&] { synchronous_slew(rig, 2.0, 20.0); });
    rig.mount->set_on_command(nullptr);
    CHECK(code == alpacacore::AlpacaError::DriverException);
    CHECK(contains(message, "horizon limit"));
    CHECK(contains(message, "position could not be read"));
    CHECK(rig.mount->count(":Te#") == 0);
}

// Review round 2, item 4 (#2296): OnStepX derives the pier side from axis2 alone, so a flip stopped part-way can
// already show the requested side. Its end position must also be at the position it slews back to.
TEST_CASE("OnStep limit stop - a flip a limit stops part-way fails even when the new pier side shows",
          "[onstep][telescope][snapshot][limit-stop][pierside]") {
    Rig rig(false);
    set_pier(rig, "B");
    connect_paused(rig);
    place(rig, kThirdOfAnHour, kWestStatus);
    REQUIRE_NOTHROW(rig.driver->set_side_of_pier(0));  // the flip east
    SECTION("stopped part-way: east shown, far from the position") {
        rig.mount->point_at(rig.driver->get_sidereal_time(), 3.0, 30.0);
        show(rig, "nNpET187#");
        const auto [code, message] = thrown_by([&] { (void)rig.driver->get_slewing(); });
        CHECK(code == alpacacore::AlpacaError::DriverException);
        CHECK(contains(message, "SideOfPier"));
    }
    SECTION("landed: east shown, at the position") {
        show(rig, "NpET187#");  // the position is unchanged
        CHECK_NOTHROW(rig.driver->get_slewing());
    }
    SECTION("stopped where it started: still west, at the position (#2885)") {
        show(rig, "nNpEW187#");  // the side the flip left is the side it ended on
        CHECK(thrown_by([&] { (void)rig.driver->get_slewing(); }).first == alpacacore::AlpacaError::DriverException);
    }
}

// #2885 for a flip west: a flip the mount stops where it started still shows pier east, side 0, at the position it
// left. The side check reads side 0 like side 1; skipping it would judge the unchanged position a landing (#3274).
TEST_CASE("OnStep limit stop - a flip west a limit stops where it started fails while the mount shows pier east",
          "[onstep][telescope][snapshot][limit-stop][pierside]") {
    Rig rig(false);
    set_pier(rig, "B");
    connect_paused(rig);
    place(rig, -kThirdOfAnHour, kEastStatus);
    REQUIRE_NOTHROW(rig.driver->set_side_of_pier(1));  // the flip west
    show(rig, "nNpET187#");                            // still east, the position unchanged
    CHECK(thrown_by([&] { (void)rig.driver->get_slewing(); }).first == alpacacore::AlpacaError::DriverException);
}

// The kept stop is raised until the next motion command or a reconnect clears it (the shared rule "A failed async
// operation body keeps its error"), as a refusal the park_home_ body kept is.
TEST_CASE("OnStep limit stop - the next motion command or a reconnect clears a kept slew stop",
          "[onstep][telescope][snapshot][limit-stop]") {
    Rig rig;
    goto_started(rig);
    show(rig, "nNpEW182#");
    REQUIRE(thrown_by([&] { (void)rig.driver->get_slewing(); }).first == alpacacore::AlpacaError::DriverException);
    SECTION("a new GOTO") {
        show(rig, "NpEW180#");  // tracking again: an equatorial slew needs it (#1274)
        rig.driver->slew_to_coordinates_async(3.0, 30.0);
        CHECK(rig.driver->get_slewing());
    }
    SECTION("AbortSlew") {
        rig.driver->abort_slew();
        CHECK_FALSE(rig.driver->get_slewing());
    }
    SECTION("MoveAxis") {
        rig.driver->move_axis(0, 1.0);
        CHECK(rig.driver->get_slewing());
        rig.driver->move_axis(0, 0.0);
    }
    SECTION("Park") {
        rig.driver->park();
        CHECK(rig.driver->get_slewing());
    }
    SECTION("a reconnect") {
        rig.driver->set_connected(false);
        connect_paused(rig);
        CHECK_FALSE(rig.driver->get_slewing());
    }
}

namespace {

// The mount tracks again (a client's Tracking write) and the driver starts another GOTO to 2 h +20, past its grace.
void goto_again(Rig& rig, const char* before) {
    show(rig, before);
    rig.driver->slew_to_coordinates_async(2.0, 20.0);
    rig.clock.advance(seconds(3));
}

}  // namespace

// Decision 0007 rule 9 with #2296: OnStepX keeps the meridian code (7) while the mount stands past the limit and still
// accepts :MS# (Goto::validate() leaves the meridian out of isGotoError()), then stops each GOTO at once. A client that
// repeats the GOTO gets the failure every time, but the log has one WARN per reason and code, whichever member started
// it; the repeats are INFO, and a status with another code arms the WARN again.
// Falsified by: fail_watched_motion_locked() and the landed path logging every stop at WARN again (no
// log_motion_stop_locked()), log_motion_stop_locked() keyed on the code alone (the third section), keeping only the
// last key logged at WARN (the fourth), or keyed on the whole message, which names the member (the last).
TEST_CASE("OnStep limit stop - GOTOs repeated into a standing meridian limit log one WARN, the repeats at INFO",
          "[onstep][telescope][snapshot][limit-stop]") {
    Rig rig;
    rig.mount->hash_acks = true;
    SECTION("repeats at INFO, re-armed by another code") {
        goto_started(rig);
        LevelCounter counter("meridian limit");
        show(rig, "nNpEW187#");
        CHECK(thrown_by([&] { (void)rig.driver->get_slewing(); }).first == alpacacore::AlpacaError::DriverException);
        for (int i = 0; i < 3; ++i) {
            goto_again(rig, "NpEW187#");  // the limit still stands
            show(rig, "nNpEW187#");
            const auto [code, message] = thrown_by([&] { (void)rig.driver->get_slewing(); });
            CHECK(code == alpacacore::AlpacaError::DriverException);
            CHECK(contains(message, "meridian limit"));
        }
        CHECK(counter.warn() == 1);
        CHECK(counter.info() == 3);
        show(rig, "nNpEW180#");  // back inside the limit
        goto_again(rig, "NpEW180#");
        show(rig, "nNpEW187#");
        CHECK(counter.warn() == 2);
    }
    SECTION("landings at the target with a standing code") {
        goto_started(rig);
        rig.mount->set_position(2.0, 20.0);
        LevelCounter counter("reached its target");
        show(rig, "nNpEW182#");
        CHECK_NOTHROW(rig.driver->get_slewing());
        goto_again(rig, "NpEW182#");
        show(rig, "nNpEW182#");
        CHECK_NOTHROW(rig.driver->get_slewing());
        CHECK(counter.warn() == 1);
        CHECK(counter.info() == 1);
    }
    SECTION("a 4.x stop after a landing with the same latched code still warns") {
        goto_started(rig, "4.24s");
        rig.mount->set_position(2.0, 20.0);
        LevelCounter counter("stopped the GOTO");
        show(rig, "nNpEW187#");  // landed, with the code: WARN "reached its target"
        CHECK_NOTHROW(rig.driver->get_slewing());
        rig.mount->set_position(12.0, 45.0);
        goto_again(rig, "NpEW187#");
        show(rig, "nNpEW187#");  // stopped short, with the same code
        CHECK(thrown_by([&] { (void)rig.driver->get_slewing(); }).first == alpacacore::AlpacaError::DriverException);
        CHECK(counter.warn() == 1);
    }
    SECTION("a client alternating a landing GOTO and a stopped one gets one WARN for each") {
        goto_started(rig);
        LevelCounter counter("general error 7");
        for (int i = 0; i < 3; ++i) {
            rig.mount->set_position(2.0, 20.0);  // at the target: lands, with the code
            if (i > 0) {
                goto_again(rig, "NpEW187#");
            }
            show(rig, "nNpEW187#");
            CHECK_NOTHROW(rig.driver->get_slewing());
            rig.mount->set_position(12.0, 45.0);  // away from it: stopped short
            goto_again(rig, "NpEW187#");
            show(rig, "nNpEW187#");
            CHECK(thrown_by([&] { (void)rig.driver->get_slewing(); }).first ==
                  alpacacore::AlpacaError::DriverException);
        }
        CHECK(counter.warn() == 2);
        CHECK(counter.info() == 4);
    }
    SECTION("a client alternating SlewToCoordinatesAsync and SlewToTargetAsync gets one WARN") {
        goto_started(rig);
        LevelCounter counter("meridian limit");
        show(rig, "nNpEW187#");
        CHECK(thrown_by([&] { (void)rig.driver->get_slewing(); }).first == alpacacore::AlpacaError::DriverException);
        for (int i = 0; i < 2; ++i) {
            show(rig, "NpEW187#");
            rig.driver->set_target_right_ascension(2.0);
            rig.driver->set_target_declination(20.0);
            rig.driver->slew_to_target_async();
            rig.clock.advance(seconds(3));
            show(rig, "nNpEW187#");
            CHECK(contains(thrown_by([&] { (void)rig.driver->get_slewing(); }).second, "SlewToTargetAsync failed"));
            goto_again(rig, "NpEW187#");
            show(rig, "nNpEW187#");
            CHECK(
                contains(thrown_by([&] { (void)rig.driver->get_slewing(); }).second, "SlewToCoordinatesAsync failed"));
        }
        CHECK(counter.warn() == 1);
        CHECK(counter.info() == 4);
    }
}

// A stop code at a GOTO's end whose position read finds the link gone reports the lost link, not a stop (#2296).
TEST_CASE("OnStep limit stop - a synchronous slew whose stop-code position read loses the link reports it",
          "[onstep][telescope][snapshot][limit-stop]") {
    Rig rig;
    connect_rates(rig);
    show(rig, "NpEW180#");
    std::atomic<int> stage{-1};  // -1: the :MS# has not gone out
    rig.mount->set_on_command([&](const std::string& chunk) {
        if (chunk.rfind(":MS", 0) == 0) {
            stage = 0;
        } else if (chunk.rfind(":GU", 0) == 0 && stage.load() == 0) {
            rig.mount->set_status("npEW180#");  // the GOTO runs
            stage = 1;
        } else if (chunk.rfind(":GU", 0) == 0 && stage.load() == 1) {
            rig.mount->set_status("nNpEW182#");  // it ends with a stop code
            rig.server.hang_up_on(":GRa#");      // and the controller hangs up on the position read that follows
            stage = 2;
        }
    });
    const LineCount read_failed(alpacacore::logging::LogLevel::Warn, "Position read after a GOTO end failed");
    const auto [code, message] = thrown_by([&] { synchronous_slew(rig, 2.0, 20.0); });
    rig.mount->set_on_command(nullptr);
    CHECK(code == alpacacore::AlpacaError::NotConnected);
    CHECK(read_failed.count() == 0);  // the lost link went up as it is, not as a failed read
    CHECK(rig.mount->count(":Te#") == 0);
}

// OnStepX answers :MS# '6' for any Limits::isGotoError() (Goto.cpp:448, Limits.cpp:273): an open limit switch, an NV or
// init error, or no date/time, as well as a target outside the limits. With the switch open (:GU# general error 3) the
// refusal names it, as the Tracking refusal does; with no code, with another digit, or on OnStep 4.x (whose codes
// latch) the text is the plain one.
// Falsified by: send_goto_locked() passing no limit cause (the open-switch section: no suffix), or passing it without
// the limit_switch_open_locked() test (the error 0 section), or limit_switch_open_locked() losing its onstepx_ test
// (the 4.x section). The other-digit section guards digit_refused() taking the cause for the '6' reason alone.
TEST_CASE("OnStep limit switch open - a GOTO refused with 6 names the switch",
          "[onstep][telescope][snapshot][limit-stop]") {
    Rig rig;
    rig.mount->hash_acks = true;
    SECTION("the switch open: the suffix") {
        connect_rates(rig);
        rig.mount->ms_reply = "6";
        show(rig, "NpEW183#");
        const auto [code, message] = thrown_by([&] { rig.driver->slew_to_coordinates_async(2.0, 20.0); });
        CHECK(code == alpacacore::AlpacaError::InvalidOperation);
        CHECK(contains(message,
                       "the target is outside the limits (:GU# general error 3, at a limit switch) (:MS# reply '6')"));
    }
    SECTION("no code: the plain text") {
        connect_rates(rig);
        rig.mount->ms_reply = "6";
        show(rig, "NpEW180#");
        const auto message = thrown_by([&] { rig.driver->slew_to_coordinates_async(2.0, 20.0); }).second;
        CHECK(contains(message, "the target is outside the limits (:MS# reply '6')"));
    }
    SECTION("another digit with the switch open: the plain text") {
        connect_rates(rig);
        rig.mount->ms_reply = "1";
        show(rig, "NpEW183#");
        const auto message = thrown_by([&] { rig.driver->slew_to_coordinates_async(2.0, 20.0); }).second;
        CHECK(contains(message, "the target is below the horizon limit (:MS# reply '1')"));
    }
    SECTION("OnStep 4.x: the plain text") {
        connect_rates(rig, "4.24s");
        rig.mount->ms_reply = "6";
        show(rig, "NpEW183#");
        const auto message = thrown_by([&] { rig.driver->slew_to_coordinates_async(2.0, 20.0); }).second;
        CHECK(contains(message, "the target is outside the limits (:MS# reply '6')"));
    }
}

// OnStepX writes :GU# general error 3 only while a limit switch is open (Limits.cpp poll()). A PulseGuide is refused
// naming the switch (Axis::poll() sets a sensing axis's base rate to 0, Axis.cpp ~659-661), a slew's
// Tracking refusal names it too. Tracking=true is not refused: OnStepX may keep tracking with a switch open. OnStep 4.x
// latches its codes, so none of this applies there.
// Falsified by: limit_switch_open_locked() returning false (the refusal and the suffix), or without its onstepx_ test
// (the OnStep 4.x section), or set_side_of_pier() throwing a text of its own (the flip section).
TEST_CASE("OnStep limit switch open - PulseGuide and a slew name the switch, Tracking=true is not refused",
          "[onstep][telescope][snapshot][limit-stop]") {
    Rig rig;
    rig.mount->hash_acks = true;
    connect_rates(rig);
    SECTION("PulseGuide is refused with the switch open, tracking or not, and sends nothing") {
        for (const char* status : {"NpEW183#", "nNpEW183#"}) {
            CAPTURE(status);
            show(rig, status);
            rig.mount->clear_log();
            const auto [code, message] = thrown_by([&] { rig.driver->pulse_guide(0, 500); });
            CHECK(code == alpacacore::AlpacaError::InvalidOperation);
            CHECK(contains(message, "limit switch"));
            CHECK(rig.mount->count(":Mg") == 0);
        }
    }
    SECTION("PulseGuide goes out with error 0") {
        show(rig, "NpEW180#");
        rig.mount->clear_log();
        CHECK_NOTHROW(rig.driver->pulse_guide(0, 500));
        CHECK(rig.mount->count(":Mgn") == 1);
    }
    SECTION("Tracking=true goes out with the switch open, as with error 0") {
        for (const char* status : {"nNpEW183#", "nNpEW180#"}) {
            CAPTURE(status);
            show(rig, status);
            rig.mount->clear_log();
            CHECK_NOTHROW(rig.driver->set_tracking(true));
            CHECK(rig.mount->count(":Te#") == 1);
        }
    }
    SECTION("a slew refused for Tracking names the switch; with error 0 it names only Tracking") {
        show(rig, "nNpEW183#");
        auto [code, message] = thrown_by([&] { rig.driver->slew_to_coordinates_async(2.0, 20.0); });
        CHECK(code == alpacacore::AlpacaError::InvalidOperation);
        CHECK(contains(message, "requires Tracking to be true"));
        CHECK(contains(message, "general error 3, at a limit switch"));
        show(rig, "nNpEW180#");
        message = thrown_by([&] { rig.driver->slew_to_coordinates_async(2.0, 20.0); }).second;
        CHECK(contains(message, "requires Tracking to be true"));
        CHECK_FALSE(contains(message, "limit switch"));
    }
    SECTION("a flip refused for Tracking names the switch; with error 0 it names only Tracking") {
        Rig flip(false);
        set_pier(flip, "B");
        connect_paused(flip);
        place(flip, kThirdOfAnHour, "nNpEW183#");
        auto [code, message] = thrown_by([&] { flip.driver->set_side_of_pier(0); });
        CHECK(code == alpacacore::AlpacaError::InvalidOperation);
        CHECK(contains(message, "SideOfPier requires Tracking to be true"));
        CHECK(contains(message, "general error 3, at a limit switch"));
        show(flip, "nNpEW180#");
        message = thrown_by([&] { flip.driver->set_side_of_pier(0); }).second;
        CHECK(contains(message, "SideOfPier requires Tracking to be true"));
        CHECK_FALSE(contains(message, "limit switch"));
        CHECK(flip.mount->count(":MN") == 0);
    }
    SECTION("OnStep 4.x: a latched code 3 refuses nothing, so :Te# can clear it") {
        Rig old;
        old.mount->hash_acks = true;
        connect_rates(old, "4.24s");
        show(old, "nNpEW183#");
        old.mount->clear_log();
        CHECK_NOTHROW(old.driver->set_tracking(true));
        CHECK_NOTHROW(old.driver->pulse_guide(0, 500));
        CHECK(old.mount->count(":Mgn") == 1);
    }
}

// A limit switch that opened and closed again while a GOTO was still braking leaves no code in the end frame. The
// failure of a GOTO that ends short keeps the first stop code any status showed; one that landed stays landed.
// Falsified by: note_motion_end_locked() not recording goto_first_stop_code_ (or judge_landing_locked() not appending
// it), or recording it on OnStep 4.x (the 4.x section), or recording it from a frame that shows no GOTO running before
// the GOTO was seen running (the code left from before the GOTO), or recording only code 3 (the horizon section), or
// judge_landing_locked() appending it only for an end frame with code 0 (the code 8 section).
TEST_CASE("OnStep limit switch open - a GOTO that ends short names the stop code a status showed",
          "[onstep][telescope][snapshot][limit-stop]") {
    Rig rig;
    rig.mount->hash_acks = true;
    SECTION("a code seen while it ran, none in the end frame, far from the target") {
        goto_started(rig);
        show(rig, "npEW183#");   // still running, the stop code showing
        show(rig, "nNpEW180#");  // the end frame: the code is gone; the fake's position is far from 2 h +20
        const auto [code, message] = thrown_by([&] { (void)rig.driver->get_slewing(); });
        CHECK(code == alpacacore::AlpacaError::DriverException);
        CHECK(contains(message, "arcsec from its target"));
        CHECK(contains(message, "general error 3, at a limit switch"));
    }
    SECTION("any limit code is named: a horizon stop (2) seen while it ran, a far miss with no code at the end") {
        goto_started(rig);
        show(rig, "npEW182#");
        show(rig, "nNpEW180#");
        const auto message = thrown_by([&] { (void)rig.driver->get_slewing(); }).second;
        CHECK(contains(message, "arcsec from its target"));
        CHECK(contains(message, "general error 2"));
    }
    SECTION("an end frame with a code that is no limit stop (8) still names the stop seen while it ran") {
        goto_started(rig);
        show(rig, "npEW183#");
        show(rig, "nNpEW188#");
        const auto message = thrown_by([&] { (void)rig.driver->get_slewing(); }).second;
        CHECK(contains(message, "arcsec from its target"));
        CHECK(contains(message, "general error 3, at a limit switch"));
    }
    SECTION("a code left from before the GOTO, read before the mount starts, is not named") {
        connect_rates(rig);
        show(rig, "NpEW180#");
        rig.mount->set_position(2.0, 20.0);  // already at the target: the #2296 watch reads the code frame as a landing
        rig.driver->slew_to_coordinates_async(2.0, 20.0);
        show(rig, "nNpEW183#");  // a frame between the :MS# and the start: no GOTO shown, an old code standing
        rig.clock.advance(seconds(3));
        show(rig, "npEW180#");  // the GOTO runs, no code
        rig.mount->set_position(12.0, 45.0);
        show(rig, "nNpEW180#");  // it ends far off, no code
        const auto message = thrown_by([&] { (void)rig.driver->get_slewing(); }).second;
        CHECK(contains(message, "arcsec from its target"));
        CHECK_FALSE(contains(message, "general error"));
    }
    SECTION("no code at all keeps the plain text") {
        goto_started(rig);
        show(rig, "npEW180#");
        show(rig, "nNpEW180#");
        const auto message = thrown_by([&] { (void)rig.driver->get_slewing(); }).second;
        CHECK(contains(message, "arcsec from its target"));
        CHECK_FALSE(contains(message, "general error"));
    }
    SECTION("a GOTO that landed within tolerance stays landed") {
        goto_started(rig);
        show(rig, "npEW183#");
        rig.mount->set_position(2.0, 20.0);
        show(rig, "nNpEW180#");
        CHECK_NOTHROW(rig.driver->get_slewing());
        CHECK(rig.mount->count(":Q#") == 0);
    }
    SECTION("OnStep 4.x latches its code: nothing is recorded") {
        goto_started(rig, "4.24s");
        show(rig, "npEW183#");
        show(rig, "nNpEW180#");
        const auto message = thrown_by([&] { (void)rig.driver->get_slewing(); }).second;
        CHECK(contains(message, "arcsec from its target"));
        CHECK_FALSE(contains(message, "general error"));
    }
}

// #4112: a general error that is no limit stop (limit_stop_reason() is nullptr: 8 sync, 9 park, 10 goto sync, 11
// unspecified) in the end frame of a GOTO is not a stop code. The GOTO is judged as usual: one that ended far from its
// target is a far miss ("The GOTO ended N arcsec from its target"), and its text carries no stop-code suffix.
// Falsified by: limit_stop_reason() returning a reason for code 8, 9, 10 or 11 (the GOTO then fails as "OnStep stopped
// the GOTO ..." with the code in it).
TEST_CASE("OnStep limit stop - a GOTO whose end frame has a general error that is no limit stop is judged as usual",
          "[onstep][telescope][snapshot][limit-stop]") {
    for (const char digit : {'8', '9', ':', ';'}) {  // codes 8 to 11: '0' + code
        CAPTURE(digit);
        Rig rig;
        rig.mount->hash_acks = true;
        goto_started(rig);
        show(rig, "npEW180#");
        show(rig, (std::string("nNpEW18") + digit + "#").c_str());
        const auto [code, message] = thrown_by([&] { (void)rig.driver->get_slewing(); });
        CHECK(code == alpacacore::AlpacaError::DriverException);
        CHECK(contains(message, "The GOTO ended"));
        CHECK(contains(message, "arcsec from its target"));
        CHECK_FALSE(contains(message, "general error"));
        CHECK_FALSE(contains(message, "OnStep stopped the GOTO"));
    }
}

// #4334: a GOTO that ends with a stop code is judged on one tolerance by both checks. While the far-miss judge (#2406)
// still judges the GOTO, a stop more than util::kLandingFarMissArcsec (600 arcsec) from the target is no landing, and
// fails with the stop code in its text, not after a "reached its target" line; only a GOTO that judge does not judge (a
// flip, a GOTO whose tracking a Tracking write changed, a GOTO no status showed running) keeps the 1 degree of #2296.
// The far-from-target cases above (7 degrees, no Tracking write) pin "beyond 1 degree". Falsified by:
// watched_goto_landed_locked() using 1 degree whatever the judge does (the first section: it logs "reached its target"
// and raises only the far-miss text, with no stop code), or 600 arcsec whatever it does (the third section: the
// Tracking-write GOTO fails).
TEST_CASE("OnStep limit stop - a stop code between 600 arcsec and 1 degree off is a far miss that names the code",
          "[onstep][telescope][snapshot][limit-stop]") {
    Rig rig;
    rig.mount->hash_acks = true;
    goto_started(rig);
    show(rig, "npEW180#");  // the GOTO runs: the far-miss judge judges its end
    SECTION("1800 arcsec off: the stop code and its reason are named, and no landing is logged") {
        LevelCounter counter("reached its target");
        rig.mount->set_position(2.0, 20.5);
        show(rig, "nNpEW182#");
        const auto [code, message] = thrown_by([&] { (void)rig.driver->get_slewing(); });
        CHECK(code == alpacacore::AlpacaError::DriverException);
        CHECK(contains(message, "general error 2"));
        CHECK(contains(message, "horizon"));
        CHECK(contains(message, "arcsec from its target"));
        CHECK(counter.warn() == 0);
        CHECK(counter.info() == 0);
    }
    SECTION("within 600 arcsec: still a landing") {
        LevelCounter counter("reached its target");
        rig.mount->set_position(2.0, 20.1);  // 360 arcsec
        show(rig, "nNpEW182#");
        CHECK_NOTHROW(rig.driver->get_slewing());
        CHECK(counter.warn() == 1);
        CHECK(rig.mount->count(":Q#") == 0);
    }
    SECTION("a Tracking write mid-GOTO leaves the far-miss judge out: 1800 arcsec off still lands") {
        rig.driver->set_tracking(true);  // changes the tracking: goto_target_ is dropped
        LevelCounter counter("reached its target");
        rig.mount->set_position(2.0, 20.5);
        show(rig, "nNpEW182#");
        CHECK_NOTHROW(rig.driver->get_slewing());
        CHECK(counter.warn() == 1);
    }
    SECTION("a Tracking write mid-GOTO: beyond 1 degree is still a stop short") {
        rig.driver->set_tracking(true);
        rig.mount->set_position(2.0, 22.0);  // 2 degrees
        show(rig, "nNpEW182#");
        CHECK(contains(thrown_by([&] { (void)rig.driver->get_slewing(); }).second,
                       "OnStep stopped the GOTO at the horizon limit (:GU# general error 2)"));
    }
}
