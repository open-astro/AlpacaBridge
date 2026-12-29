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

// The watch over a running OnStep Park or FindHome: how it ends, its bound, and the home geometry flags it needs
// (issues #2296, #3630).

#include <alpacacore/telescope_driver.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/logging.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <exception>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "catch2_compat.h"
#include "driver_rig.h"
#include "onstep_log_probes.h"
#include "onstep_telescope_rig.h"

namespace {

using alpacacore::test::error_code_of;
using alpacacore::test::thrown_by;
using alpacacore::test::onstep_telescope::base_rate;
using alpacacore::test::onstep_telescope::connect_paused;
using alpacacore::test::onstep_telescope::connect_rates;
using alpacacore::test::onstep_telescope::contains;
using alpacacore::test::onstep_telescope::elapse;
using alpacacore::test::onstep_telescope::LevelCounter;
using alpacacore::test::onstep_telescope::LineCount;
using alpacacore::test::onstep_telescope::lose_and_relink;
using alpacacore::test::onstep_telescope::Rig;
using alpacacore::test::onstep_telescope::show;
using alpacacore::test::onstep_telescope::synchronous_slew;
using alpacacore::test::onstep_telescope::ThrowAtLog;
using std::chrono::milliseconds;
using std::chrono::seconds;

// A link fault takes priority over a stored motion failure without clearing it (#4195).
void check_motion_failure(Rig& rig, const auto& read, const char* expected) {
    const auto kept = thrown_by(read);
    REQUIRE(kept.first == alpacacore::AlpacaError::DriverException);
    REQUIRE(contains(kept.second, expected));

    rig.mount->garble_position = true;
    for (int i = 0; i < 3; ++i) REQUIRE(rig.tick());
    REQUIRE_FALSE(rig.driver->get_link_fault().empty());
    const auto [code, message] = thrown_by(read);
    CHECK(code == alpacacore::AlpacaError::DriverException);
    CHECK(contains(message, "OnStep mount communications compromised"));

    rig.mount->garble_position = false;
    REQUIRE(rig.tick());
    REQUIRE(rig.driver->get_link_fault().empty());
    CHECK(thrown_by(read) == kept);
}

}  // namespace

// #3371: a status read right after the Park command, before the mount shows 'I' or a GOTO, is no sign that the park
// ended: the watch waits for one that is.
// Falsified by: onstep_telescope_driver.cpp note_motion_end_locked drop "reason != nullptr || watched.saw_motion"
// (AtPark raises "Park failed" for a park that has only just begun).
TEST_CASE("OnStep park watch - a status from before the park shows any motion does not fail it",
          "[onstep][telescope][snapshot][limit-stop]") {
    Rig rig;
    connect_rates(rig);
    show(rig, "NpEW180#");
    rig.driver->park();
    show(rig, "nNpEW180#");  // not yet parking
    CHECK_NOTHROW(rig.driver->get_at_park());
    show(rig, "nIEW180#");   // parking
    show(rig, "nNPEW180#");  // parked
    CHECK(rig.driver->get_at_park());
}

// Item 5 (#2296): a watched park fails when the mount ends it without parking (a handset abort, a park that gave up),
// once a status showed it running, and when it has not ended 20 minutes after the Park command (a time a GOTO waits
// at home, 'w', not counted). The bound only reports: nothing is sent to the mount.
TEST_CASE("OnStep park watch - a park ended without parking or never ended fails AtPark, a slow park parks",
          "[onstep][telescope][snapshot][limit-stop]") {
    Rig rig;
    connect_rates(rig);
    show(rig, "NpEW180#");
    rig.driver->park();
    show(rig, "nIEW180#");  // parking
    SECTION("ended without parking") {
        show(rig, "nNpEW180#");
        check_motion_failure(
            rig, [&] { (void)rig.driver->get_at_park(); }, "Park failed: the mount ended the park without parking");
    }
    SECTION("never ends: fails at the bound, not one step before") {
        elapse(rig, std::chrono::minutes(20) - milliseconds(1));
        CHECK_NOTHROW(rig.driver->get_at_park());
        rig.clock.advance(milliseconds(1));
        CHECK(contains(thrown_by([&] { (void)rig.driver->get_at_park(); }).second,
                       "did not finish the park within 20 minutes"));
        CHECK(rig.mount->count(":Q") == 0);
    }
    SECTION("a wait at home restarts the bound") {
        rig.clock.advance(std::chrono::minutes(20) - milliseconds(1));
        show(rig, "nIwEW180#");
        rig.clock.advance(milliseconds(1));
        CHECK_NOTHROW(rig.driver->get_at_park());
    }
    SECTION("a slow park that takes most of the bound parks") {
        rig.clock.advance(std::chrono::minutes(20) - seconds(1));
        show(rig, "nIEW180#");
        show(rig, "nNPEW180#");
        rig.clock.advance(seconds(5));
        CHECK(rig.driver->get_at_park());
        CHECK_FALSE(rig.driver->get_slewing());
    }
}

// Item 6 (#2296): a home that ran as a GOTO and ends away from home fails AtHome; one that never ends fails at the
// bound. A home with switches and no limit-switch code is left to the bound: after the switches OnStepX before upstream
// 76a6e0a8 (released 10.30e and earlier) moves on to the sense offset with no sign in :GU# (Home.cpp guideDone()), and
// a home is not judged before a status shows it running.
TEST_CASE("OnStep home watch - a home ended away from home or never ended fails AtHome, a switch home reaches home",
          "[onstep][telescope][snapshot][limit-stop]") {
    Rig rig;
    connect_rates(rig);
    show(rig, "NpEW180#");
    rig.driver->find_home();
    SECTION("a GOTO home ended away from home") {
        show(rig, "nphEW180#");
        show(rig, "nNpEW180#");
        check_motion_failure(
            rig, [&] { (void)rig.driver->get_at_home(); },
            "FindHome failed: the mount ended the home without reaching home");
    }
    SECTION("never ends: fails at the bound, not one step before") {
        show(rig, "nNphgEW180#");  // a home with switches
        elapse(rig, std::chrono::minutes(20) - milliseconds(1));
        CHECK_NOTHROW(rig.driver->get_at_home());
        rig.clock.advance(milliseconds(1));
        CHECK(contains(thrown_by([&] { (void)rig.driver->get_at_home(); }).second,
                       "did not finish the home within 20 minutes"));
    }
    SECTION("first frames show nothing, then switches, an invisible offset move, and home") {
        show(rig, "nNpEW180#");
        show(rig, "nNpEW180#");
        CHECK_NOTHROW(rig.driver->get_at_home());
        show(rig, "nNphgEW180#");
        show(rig, "nNpEW180#");  // the move to the sense offset
        show(rig, "nNpEW180#");
        CHECK_NOTHROW(rig.driver->get_at_home());
        show(rig, "nNpHEo180#");
        CHECK(rig.driver->get_at_home());
    }
    SECTION("a home whose first status after :hC# ends it with a stop code") {
        show(rig, "nNpEW183#");
        const auto [code, message] = thrown_by([&] { (void)rig.driver->get_at_home(); });
        CHECK(code == alpacacore::AlpacaError::DriverException);
        CHECK(contains(message, "limit switch"));
    }
    SECTION("a GOTO home reaches home") {
        show(rig, "nphEW180#");
        show(rig, "nNpHEo180#");
        CHECK(rig.driver->get_at_home());
    }
}

// #2296 leftover: a mount built with a tangent arm (OnStep 4.x, OnStepX) or a sector gear (OnStepX) centres that axis
// on FindHome, and neither firmware then reports 'H' (4.x MoveTo.ino sets atHome only without a tangent arm; OnStepX
// Home::request() and guideDone() leave no home state). So that home is not watched: AtHome stays false and no failure
// is kept. The flags are read once a session, at connect (#3630); a reply that is neither '1' nor '0' leaves them
// unknown, so that home is watched and the next FindHome reads them again.
// A firmware whose version did not read at connect is asked :GXEG# too: only one identified as 4.x has no sector gear.
// Falsified by: finish_park_or_home_locked() watching every home again (dropping the home_moves_one_axis_ check),
// read_home_geometry_locked() caching a reply that is neither digit as false (the fourth section), or asking :GXEG#
// only when onstepx_ is set (the last), or get_bare_flag() comparing a '#'-framed reply with its '#' (the fifth).
TEST_CASE("OnStep home watch - a tangent-arm or sector-gear mount's FindHome ends without AtHome and is not failed",
          "[onstep][telescope][snapshot][limit-stop]") {
    Rig rig(false);  // the mount's site: a configured one costs two bare-digit acks a connect, and none matters here
    SECTION("OnStep 4.x tangent arm, home as a GOTO") {
        {
            std::lock_guard<std::mutex> lock(rig.mount->mutex);
            rig.mount->gxef = "1";
        }
        connect_rates(rig, "4.24s");
        show(rig, "NpEW180#");
        rig.driver->find_home();
        show(rig, "nphEW180#");  // the home GOTO to the arm centre
        show(rig, "nNpEW180#");  // ended, with no 'H'
        CHECK_NOTHROW(rig.driver->get_at_home());
        CHECK_FALSE(rig.driver->get_at_home());
        CHECK_NOTHROW(rig.driver->get_slewing());
    }
    SECTION("OnStepX sector gear, home with switches") {
        {
            std::lock_guard<std::mutex> lock(rig.mount->mutex);
            rig.mount->gxeg = "1";
        }
        connect_rates(rig);
        show(rig, "NpEW180#");
        rig.driver->find_home();
        show(rig, "nNphgEW180#");
        show(rig, "nNpEW180#");
        elapse(rig, std::chrono::minutes(21));  // past the 20-minute bound
        CHECK_NOTHROW(rig.driver->get_at_home());
        CHECK_NOTHROW(rig.driver->get_slewing());
    }
    SECTION("a mount without either is still watched, and the flags are read once, at connect") {
        connect_rates(rig, "4.24s");
        show(rig, "NpEW180#");
        rig.driver->find_home();
        show(rig, "nphEW180#");
        show(rig, "nNpEW180#");
        CHECK(contains(thrown_by([&] { (void)rig.driver->get_at_home(); }).second,
                       "the mount ended the home without reaching home"));
        show(rig, "nNpEW180#");
        rig.driver->find_home();
        CHECK(rig.mount->count(":GXEF") == 1);
        CHECK(rig.mount->count(":GXEG") == 0);  // OnStep 4.x is not asked
    }
    SECTION("a flag reply that is neither digit is read again at the next FindHome") {
        {
            std::lock_guard<std::mutex> lock(rig.mount->mutex);
            rig.mount->gxef = "x";  // a garbled first reply from a tangent-arm mount
        }
        connect_rates(rig, "4.24s");
        show(rig, "NpEW180#");
        CHECK(rig.mount->count(":GXEF") == 1);  // the connect read: unknown
        rig.driver->find_home();
        CHECK(rig.mount->count(":GXEF") == 2);  // FindHome's fallback read: still unknown
        show(rig, "nphEW180#");
        show(rig, "nNpEW180#");  // unknown: watched, as before
        CHECK(contains(thrown_by([&] { (void)rig.driver->get_at_home(); }).second,
                       "the mount ended the home without reaching home"));
        {
            std::lock_guard<std::mutex> lock(rig.mount->mutex);
            rig.mount->gxef = "1";
        }
        rig.driver->find_home();
        CHECK(rig.mount->count(":GXEF") == 3);
        show(rig, "nphEW180#");
        show(rig, "nNpEW180#");  // ended, with no 'H'
        CHECK_NOTHROW(rig.driver->get_at_home());
        CHECK_FALSE(rig.driver->get_at_home());
    }
    SECTION("a flag answered with a '#' is read as the digit, and leaves nothing behind") {
        {
            std::lock_guard<std::mutex> lock(rig.mount->mutex);
            rig.mount->gxef = "1#";  // a build that frames the reply: the bare read stops at the '#' and drops it
        }
        connect_rates(rig, "4.24s");
        show(rig, "NpEW180#");
        rig.driver->find_home();
        show(rig, "nphEW180#");
        show(rig, "nNpEW180#");
        // Not watched (read as a tangent arm), and the home and status exchanges after the flag read are not shifted
        // by a stray '#': a leftover would end the next '#' reply at once and fail the home.
        CHECK(rig.mount->count(":GXEF") == 1);
        CHECK_NOTHROW(rig.driver->get_at_home());
        CHECK_FALSE(rig.driver->get_at_home());
        CHECK_NOTHROW(rig.driver->get_slewing());
    }
    SECTION("an OnStepX sector gear whose firmware version did not read is still asked") {
        {
            std::lock_guard<std::mutex> lock(rig.mount->mutex);
            rig.mount->gxeg = "1";
        }
        connect_rates(rig, "");  // :GVN# gives no version: onstepx_ stays false
        show(rig, "NpEW180#");
        rig.driver->find_home();
        CHECK(rig.mount->count(":GXEG") == 1);
        show(rig, "nNphgEW180#");
        show(rig, "nNpEW180#");
        elapse(rig, std::chrono::minutes(21));  // past the 20-minute bound
        CHECK_NOTHROW(rig.driver->get_at_home());
        CHECK_NOTHROW(rig.driver->get_slewing());
    }
}

// #2296 leftover: the park and home bound relies on the status poll reading :GU# for as long as the driver is
// connected (expire_watched_motion_locked()), so the end frame of a park is read before the bound passes. This runs
// the real poll on the task clock: it reads the parking and parked frames, and goes on reading while parked, so a park
// that finished is never failed at 20 minutes.
// Falsified by: run_status_poller()/poll_status_once() skipping the :GU# sample while a park is pending or watched, or
// while the frame shows parked.
TEST_CASE(
    "OnStep park watch - the status poll reads :GU# through a park and while parked, so a finished park "
    "outlives the bound",
    "[onstep][telescope][snapshot][limit-stop]") {
    Rig rig;
    rig.mount->set_status("NpEW180#");
    rig.connect();
    REQUIRE(rig.clock.wait_for_waiters(1, seconds(2)));  // the poll is parked
    rig.driver->park();
    REQUIRE(rig.mount->count(":hP#") == 1);  // sent from the call: the mount showed no motion to stop first
    const auto step = [&](std::chrono::milliseconds by) {
        rig.clock.advance(by);
        REQUIRE(rig.clock.wait_for_woken_settled(seconds(5)));
        REQUIRE(rig.clock.wait_for_waiters(1, seconds(2)));
    };
    rig.mount->set_status("nIEW180#");  // parking
    step(seconds(1));
    rig.mount->set_status("nNPEW180#");  // parked
    step(seconds(1));
    const auto reads = rig.mount->count(":GU");
    for (int i = 0; i < 21; ++i) {
        step(std::chrono::minutes(1));
    }
    CHECK(rig.mount->count(":GU") >= reads + 21);  // a read every tick while parked
    CHECK_NOTHROW(rig.driver->get_at_park());
    CHECK(rig.driver->get_at_park());
    CHECK_FALSE(rig.driver->get_slewing());
    CHECK(rig.mount->count(":Q") == 0);
}

// #2296 leftover: a slow mount can take more than 20 minutes for a healthy park or home (OnStep 4.x searches for its
// home switches at a quarter of the base rate at the slowest preset). The bound is 2160 s divided by the base slew
// rate (:GX93# us/step, :GXE4# steps per degree, read at connect), never under 20 minutes and never over 24 hours
// (capped in double before the cast), and a watch keeps the bound
// it was taken with, so a relink that reads the rate again after judging the carried watch does not shorten it.
// Falsified by: expire_watched_motion_locked() comparing against the fixed 20-minute floor again (the first three
// sections), a session-level bound that the relink's reset_session_state_locked() puts back to the floor before the
// carried watch is judged (the third), seed_motion_bounds_locked() dropping the floor (the fourth), or
// dropping the std::min cap (the last), or kParkHomeTravelSeconds back at 1080 (the first: 72 minutes). A rate that
// does not read keeps 20 minutes: the default mount answers "0#" to both, as in "OnStep park watch - a park ended
// without parking or never ended fails AtPark, a slow park parks".
TEST_CASE("OnStep park watch - the park and home bound follows a slow mount's base slew rate, never under 20 minutes",
          "[onstep][telescope][snapshot][limit-stop]") {
    Rig rig(false);  // the mount's site: a configured one costs two bare-digit acks a connect, and none matters here
    SECTION("a 0.25 deg/s base gives 144 minutes") {
        base_rate(rig, "1000.000", "4000");
        connect_rates(rig);
        show(rig, "NpEW180#");
        rig.driver->park();
        const auto parked_at = rig.clock.now();
        show(rig, "nIEW180#");
        elapse(rig, std::chrono::minutes(20) + seconds(1));
        CHECK_NOTHROW(rig.driver->get_at_park());
        elapse(rig, std::chrono::minutes(144) - (rig.clock.now() - parked_at) - milliseconds(1));
        CHECK_NOTHROW(rig.driver->get_at_park());
        rig.clock.advance(milliseconds(1));
        CHECK(contains(thrown_by([&] { (void)rig.driver->get_at_park(); }).second,
                       "did not finish the park within 144 minutes"));
        CHECK(rig.mount->count(":Q") == 0);
    }
    SECTION("a FindHome on the same mount") {
        base_rate(rig, "1000.000", "4000");
        connect_rates(rig);
        show(rig, "NpEW180#");
        rig.driver->find_home();
        show(rig, "nNphgEW180#");  // a home with switches
        elapse(rig, std::chrono::minutes(21));
        CHECK_NOTHROW(rig.driver->get_at_home());
    }
    SECTION("a park a relink carries over keeps its bound") {
        base_rate(rig, "1000.000", "4000");
        connect_rates(rig);
        show(rig, "NpEW180#");
        rig.driver->park();
        rig.mount->set_status("nIEW180#");
        rig.clock.advance(std::chrono::minutes(30));
        lose_and_relink(rig);
        REQUIRE(rig.mount->count(":Q") == 0);
        CHECK_NOTHROW(rig.driver->get_at_park());
        show(rig, "nNPEW180#");
        CHECK(rig.driver->get_at_park());
    }
    SECTION("a fast mount keeps the floor") {
        base_rate(rig, "100.000", "4000");  // 2.5 deg/s: 864 s, under the floor
        connect_rates(rig);
        show(rig, "NpEW180#");
        rig.driver->park();
        show(rig, "nIEW180#");
        elapse(rig, std::chrono::minutes(20) - milliseconds(1));
        CHECK_NOTHROW(rig.driver->get_at_park());
        rig.clock.advance(milliseconds(1));
        CHECK(contains(thrown_by([&] { (void)rig.driver->get_at_park(); }).second,
                       "did not finish the park within 20 minutes"));
    }
    SECTION("a very slow mount is capped at 24 hours") {
        base_rate(rig, "1000000.000", "4000");  // 0.00025 deg/s: 50 days of travel
        connect_rates(rig);
        show(rig, "NpEW180#");
        rig.driver->park();
        show(rig, "nIEW180#");
        elapse(rig, std::chrono::hours(24) - milliseconds(1));
        CHECK_NOTHROW(rig.driver->get_at_park());
        rig.clock.advance(milliseconds(1));
        CHECK(contains(thrown_by([&] { (void)rig.driver->get_at_park(); }).second,
                       "did not finish the park within 1440 minutes"));
    }
}

// A tangent-arm flag that does not read (#2296) leaves the home geometry unknown at connect (#3630, which never fails
// the connect): the home is watched as before, FindHome is the fallback that reads the flags again and goes out.
TEST_CASE("OnStep home watch - a tangent-arm read that fails at connect leaves the home watched",
          "[onstep][telescope][snapshot]") {
    Rig rig;
    {
        std::lock_guard<std::mutex> lock(rig.mount->mutex);
        rig.mount->gxef = std::string(2000, '1');
    }
    LevelCounter logged("Tangent-arm and sector-gear flags not read");
    connect_paused(rig);
    CHECK(rig.driver->get_connected());
    CHECK(logged.info() == 1);  // the connect read
    CHECK(rig.mount->count(":GXEF#") == 1);
    REQUIRE_NOTHROW(rig.driver->find_home());
    CHECK(logged.info() == 2);  // FindHome's fallback read
    CHECK(rig.mount->count(":GXEF#") == 2);
    CHECK(rig.mount->count(":hC#") == 1);
    CHECK(rig.mount->count(":GXEG#") == 0);  // the reads ended at :GXEF#
}

// A link lost on the connect read is treated as on the connect's other reads (the pier settings, the status seed):
// the read itself throws, the connect goes on, and the link check at its end fails it (#1895). Nothing is left
// connected.
TEST_CASE("OnStep home watch - a tangent-arm read that loses the link fails the connect",
          "[onstep][telescope][snapshot]") {
    Rig rig;
    rig.server.hang_up_on(":GXEF#");
    CHECK_THROWS(rig.driver->set_connected(true));
    CHECK_FALSE(rig.driver->get_connected());
}

// FindHome is the fallback when the connect read left the flags unknown (a garbled reply): a link lost on that read
// is the lost link it is, FindHome reports it and sends no :hC#.
TEST_CASE("OnStep home watch - FindHome's fallback tangent-arm read that loses the link fails FindHome",
          "[onstep][telescope][snapshot]") {
    Rig rig;
    {
        std::lock_guard<std::mutex> lock(rig.mount->mutex);
        rig.mount->gxef = "x";  // neither digit: unknown after the connect
    }
    connect_paused(rig);
    rig.server.hang_up_on(":GXEF#");
    CHECK(error_code_of([&] { rig.driver->find_home(); }) == alpacacore::AlpacaError::NotConnected);
    CHECK(rig.mount->count(":hC#") == 0);
}

// #3630: the flags are read at connect, so FindHome sends no bare-digit read (each waits out its timeout; over Wi-Fi
// the two took 0.75 s and put FindHome past ConformU's 1 s target), and the value read at connect still drives the
// home watch.
TEST_CASE("OnStep home watch - FindHome sends no flag reads after a connect that read them",
          "[onstep][telescope][snapshot]") {
    Rig rig(false);
    {
        std::lock_guard<std::mutex> lock(rig.mount->mutex);
        rig.mount->gxef = "1";
    }
    connect_rates(rig);
    CHECK(rig.mount->count(":GXEF") == 1);
    show(rig, "NpEW180#");
    rig.driver->find_home();
    CHECK(rig.mount->count(":GXEF") == 1);  // unchanged by FindHome
    CHECK(rig.mount->count(":GXEG") == 0);
    CHECK(rig.mount->count(":hC#") == 1);
    show(rig, "nNpEW180#");  // ended with no 'H': not watched, as the tangent arm read at connect says
    CHECK_NOTHROW(rig.driver->get_at_home());
    CHECK_FALSE(rig.driver->get_at_home());
}

// #3630: a reconnect is a new session and reads the flags again.
TEST_CASE("OnStep home watch - a reconnect reads the flags again", "[onstep][telescope][snapshot]") {
    Rig rig(false);
    connect_rates(rig);
    CHECK(rig.mount->count(":GXEF") == 1);
    rig.driver->set_connected(false);
    {
        std::lock_guard<std::mutex> lock(rig.mount->mutex);
        rig.mount->gxef = "1";
    }
    rig.driver->set_connected(true);
    CHECK(rig.mount->count(":GXEF") == 2);
    show(rig, "NpEW180#");
    rig.driver->find_home();
    CHECK(rig.mount->count(":GXEF") == 2);
    show(rig, "nNpEW180#");
    CHECK_FALSE(rig.driver->get_at_home());
    CHECK_NOTHROW(rig.driver->get_slewing());  // the new value is in use: not watched
}

// A home on the switches shows 'N' (no GOTO) and 'h' for the whole search (hardware, DIY OnStepX 10.30h:
// "nNphgvEo180"), so Slewing, which follows the GOTO, read false after the first second. While the FindHome this driver
// started is watched or one from a hand controller, Slewing follows 'h' through the search. OnStepX from upstream
// 76a6e0a8 (first released in 10.30f) keeps 'h' through the move to the sense offset; before it nothing shows for it,
// so Slewing reads false there (the frame below). Falsified by: get_slewing_locked() dropping the "status.is_homing"
// term (the search reads not slewing, in both sections), or adding the old watched-home term back (the sense-offset
// frame and the failed home with no code read slewing).
TEST_CASE("OnStep home watch - Slewing follows 'h' through a switch home",
          "[onstep][telescope][snapshot][limit-stop]") {
    Rig rig;
    connect_rates(rig);
    show(rig, "NpEW180#");
    SECTION("a FindHome this driver started") {
        rig.driver->find_home();
        rig.clock.advance(seconds(3));  // the request window is over
        show(rig, "nNphgEW180#");
        CHECK(rig.driver->get_slewing());
        elapse(rig, seconds(60));
        CHECK(rig.driver->get_slewing());
        show(rig, "nNpEW180#");  // the move to the sense offset on OnStepX before 76a6e0a8: nothing in :GU#
        CHECK_FALSE(rig.driver->get_slewing());
        show(rig, "nNpHEo180#");
        CHECK_FALSE(rig.driver->get_slewing());
        CHECK(rig.driver->get_at_home());
    }
    SECTION("a FindHome from a hand controller or another program follows 'h'") {
        show(rig, "nNphEW180#");
        CHECK(rig.driver->get_slewing());
        show(rig, "nNpEW180#");
        CHECK_FALSE(rig.driver->get_slewing());
    }
}

// OnStepX refuses a home while a GOTO runs (10.30h Home.cpp request()), so an 'h' with no GOTO that shows during a
// synchronous slew's wait is a home a hand controller started after this GOTO ended, between two polls. Slewing
// follows that 'h', so the wait used to run on to the GOTO bound and stop the home with :Q#, then throw. The wait now
// ends with the GOTO, and the home is left running.
// Falsified by: wait_for_slew_complete_locked() waiting on !get_slewing_locked() alone (dropping
// "other_home_after_goto_locked()": the call never returns before the bound, and :Q# goes out), or
// other_home_after_goto_locked() always answering false.
TEST_CASE("OnStep home watch - a hand-controller home that shows after a synchronous GOTO ended does not stop it",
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
            rig.mount->set_status("nNphgEW180#");  // it ended; a hand controller's home runs
            stage = 2;
        }
    });
    CHECK_NOTHROW(synchronous_slew(rig, 12.0, 45.0));  // the fake sits at 12 h +45: the GOTO landed
    rig.mount->set_on_command(nullptr);
    CHECK(rig.mount->count(":Q#") == 0);
    CHECK(rig.mount->count(":hQ#") == 0);
}

// The same frame ('h', no GOTO) does not end the wait while something else holds Slewing true: a MoveAxis the client
// started during the slew, or an AbortSlew's stop (a :Q# is owed until its check sees the mount at rest). The home is
// no part of the slew, but the wait must not return over that motion. The third guard in
// other_home_after_goto_locked(), slew_hold_, has no section: a frame with no GOTO clears the hold as it is read
// (refresh_status_locked()), and the dispatch's write-through shows the GOTO until then, so the wait never sees 'h'
// with the hold armed. Falsified by: dropping "manual_axis_slewing_[0] || manual_axis_slewing_[1] ||" from
// other_home_after_goto_locked() (the MoveAxis section returns while the move runs), or "relink_stop_.stop_owed() ||"
// (the AbortSlew section returns while the stop is owed).
TEST_CASE("OnStep home watch - a hand-controller home does not end a synchronous GOTO's wait over other motion",
          "[onstep][telescope][snapshot][limit-stop]") {
    Rig rig;
    connect_rates(rig);
    show(rig, "NpEW180#");
    std::atomic<int> stage{-1};  // -1: the :MS# has not gone out; 1: a :GU# showed the GOTO running
    rig.mount->set_on_command([&](const std::string& chunk) {
        if (chunk.rfind(":MS", 0) == 0) {
            stage = 0;
        } else if (chunk.rfind(":GU", 0) == 0 && stage.load() == 0) {
            rig.mount->set_status("npEW180#");  // the GOTO runs
            stage = 1;
        }
    });
    std::exception_ptr error;
    std::atomic<bool> done{false};
    std::thread slew([&] {
        try {
            rig.driver->slew_to_coordinates(12.0, 45.0);
        } catch (...) {
            error = std::current_exception();
        }
        done = true;
    });
    const auto step = [&](int times) {
        for (int i = 0; i < times && !done.load(); ++i) {
            if (rig.clock.wait_for_waiters(1, milliseconds(50))) {
                rig.clock.advance(milliseconds(250));
                (void)rig.clock.wait_for_woken_settled(seconds(5));
            }
        }
    };
    for (int i = 0; i < 40 && stage.load() < 1; ++i) {
        step(1);
    }
    REQUIRE(stage.load() == 1);
    rig.driver->move_axis(0, 1.0);
    SECTION("a MoveAxis that runs") {
        rig.mount->set_status("nNphEW180#");  // the GOTO ended; a hand controller's home runs
        step(8);
        CHECK_FALSE(done.load());
        rig.driver->move_axis(0, 0.0);
        rig.mount->set_status("nNpEW180#");  // everything ended
    }
    SECTION("the stop of an AbortSlew that is still owed") {
        rig.driver->abort_slew();
        rig.mount->set_status("nNphEW180#");
        step(4);
        CHECK_FALSE(done.load());
        rig.mount->set_status("nNpEW180#");
    }
    for (int i = 0; i < 40 && !done.load(); ++i) {
        step(1);
    }
    alpacacore::test::join_or_abort(slew, [&] { return done.load(); }, rig.clock, milliseconds(250));
    rig.mount->set_on_command(nullptr);
    CHECK(error == nullptr);
    CHECK(rig.mount->count(":hQ#") == 0);
}

// A home someone else starts right after this driver's GOTO ends that GOTO: OnStepX refuses a home while a GOTO runs
// (10.30h Home.cpp request()), and this driver's own GOTO never shows 'h' (only Home.cpp sets HS_HOMING), so an 'h' in
// a frame after the GOTO is a new home. Its target is dropped: the home, which has moved the mount 45 degrees of RA
// from the target, is no far miss (no :Q#), the GOTO bound does not stop it, and Slewing follows it. A mount with
// switches shows the home as 'h' with no GOTO; one without runs it as a GOTO (Home.cpp l.137-139), 'h' with a GOTO and
// no 'N'. Falsified by: judge_landing_locked() not testing end_goto_for_other_home_locked() (the "no GOTO" sections: a
// far miss, :Q#); finish_slew_if_ended_locked() not calling it for a frame with a GOTO (the "poll" sections with a
// GOTO: the GOTO bound stops the home, and the far miss is judged when it ends); other_home_after_goto_locked()
// requiring
// "!status.is_slewing" again (the synchronous section with a GOTO runs to the bound and stops the home).
TEST_CASE("OnStep home watch - a home someone else started right after a GOTO is not that GOTO's far miss",
          "[onstep][telescope][snapshot][limit-stop]") {
    constexpr double kFarRaHours = 15.0;  // 3 hours (45 degrees) of RA from the GOTO's target
    Rig rig;
    connect_rates(rig);
    show(rig, "NpEW180#");
    // The home after the call or the poll has run for far longer than the GOTO bound; it ends by itself.
    const auto home_runs_on_and_ends = [&] {
        CHECK_NOTHROW(rig.driver->get_slewing());
        CHECK(rig.driver->get_slewing());
        for (int i = 0; i < 3; ++i) {
            elapse(rig, seconds(500));  // past the longest GOTO bound (20 minutes)
        }
        CHECK_NOTHROW(rig.driver->get_slewing());
        CHECK(rig.driver->get_slewing());
        show(rig, "NpHEo180#");
        CHECK_NOTHROW(rig.driver->get_slewing());
        CHECK_FALSE(rig.driver->get_slewing());
        CHECK(rig.mount->count(":Q#") == 0);
        CHECK(rig.mount->count(":hQ#") == 0);
        CHECK(rig.mount->count(":MS#") == 1);
    };
    const auto synchronous_slew_over = [&](const char* home_status) {
        std::atomic<int> stage{-1};  // -1: the :MS# has not gone out
        rig.mount->set_on_command([&, home_status](const std::string& chunk) {
            if (chunk.rfind(":MS", 0) == 0) {
                stage = 0;
            } else if (chunk.rfind(":GU", 0) == 0 && stage.load() == 0) {
                rig.mount->set_status("pEW180#");  // the GOTO runs
                stage = 1;
            } else if (chunk.rfind(":GU", 0) == 0 && stage.load() == 1) {
                rig.mount->set_position(kFarRaHours, 45.0);  // it ended, and someone's home has moved the mount
                rig.mount->set_status(home_status);
                stage = 2;
            }
        });
        CHECK_NOTHROW(synchronous_slew(rig, 12.0, 45.0));
        rig.mount->set_on_command(nullptr);
        home_runs_on_and_ends();
    };
    const auto poll_over = [&](const char* home_status) {
        rig.driver->slew_to_coordinates_async(12.0, 45.0);
        show(rig, "pEW180#");  // the GOTO runs
        rig.clock.advance(seconds(3));
        rig.mount->set_position(kFarRaHours, 45.0);
        show(rig, home_status);
        home_runs_on_and_ends();
    };
    SECTION("synchronous, a home on switches: 'h' with no GOTO") { synchronous_slew_over("NphgEW180#"); }
    SECTION("synchronous, a home with no switches: 'h' with a GOTO") { synchronous_slew_over("phEW180#"); }
    SECTION("poll, a home on switches: 'h' with no GOTO") { poll_over("NphgEW180#"); }
    SECTION("poll, a home with no switches: 'h' with a GOTO") { poll_over("phEW180#"); }
}

// OnStepX 10.30h answers :hP# '0' with :GE# 17 (controller in standby) while the mount is not enabled (Park.cpp:111;
// the axes are off after a boot, Mount.cpp:109-111), and enables it only afterwards (Park.cpp:123). Tracking on enables
// it (Mount.cpp tracking()), so a Park that meets code 17 sends :Te# and :hP# again, in the same sequence. A second
// refusal puts tracking back off (:Td#) and names the second code. OnStep 4.x is not asked to.
// Falsified by: try_park_or_home_locked() not calling park_after_standby_locked() for code 17 (no retry: Park throws
// "controller in standby"); park_after_standby_locked() sending no :Te# (the second :hP# is refused again);
// park_after_standby_locked() sending no :Td# before it throws (the second-refusal section); throwing the first code
// instead of the second (the text); dropping the `onstepx_` test in try_park_or_home_locked() (the 4.x section sends
// :Te#).
TEST_CASE("OnStep park - a park refused in standby right after a boot enables the mount with :Te# and goes on",
          "[onstep][telescope][snapshot]") {
    Rig rig;
    const auto commands_from = [&](std::size_t from) {
        // From the first :hP# (a :GU# status read comes before it).
        auto all = rig.mount->commands();
        auto first = all.begin() + static_cast<std::ptrdiff_t>(from);
        first = std::find(first, all.end(), ":hP#");
        return std::vector<std::string>(first, all.end());
    };
    SECTION("taken after :Te#") {
        connect_rates(rig, "10.30h");
        show(rig, "nNpEW180#");
        rig.mount->refuse(":hP", "17#");
        rig.mount->set_on_command([&](const std::string& chunk) {
            if (chunk.rfind(":Te", 0) == 0) rig.mount->unscript(":hP");  // tracking on enabled the mount
        });
        const auto before = rig.mount->commands().size();
        CHECK_NOTHROW(rig.driver->park());
        rig.mount->set_on_command(nullptr);
        const auto sent = commands_from(before);
        REQUIRE(sent.size() >= 4);
        CHECK(sent[0] == ":hP#");
        CHECK(sent[1] == ":GE#");
        CHECK(sent[2] == ":Te#");
        CHECK(sent[3] == ":hP#");
        CHECK(rig.mount->count(":Td#") == 0);
        CHECK(rig.driver->get_slewing());  // the park runs
    }
    SECTION("refused again: tracking goes back off and the second code is named") {
        connect_rates(rig, "10.30h");
        show(rig, "nNpEW180#");
        rig.mount->refuse(":hP", "17#");
        rig.mount->set_on_command([&](const std::string& chunk) {
            if (chunk.rfind(":Te", 0) == 0) rig.mount->refuse(":hP", "19#");  // a different refusal the second time
        });
        const auto before = rig.mount->commands().size();
        const auto [code, message] = thrown_by([&] { rig.driver->park(); });
        rig.mount->set_on_command(nullptr);
        CHECK(code == alpacacore::AlpacaError::InvalidOperation);
        CHECK(contains(message, "Park refused by the mount (goto already active)"));
        const auto sent = commands_from(before);
        REQUIRE(sent.size() >= 5);
        CHECK(sent[0] == ":hP#");
        CHECK(sent[1] == ":GE#");
        CHECK(sent[2] == ":Te#");
        CHECK(sent[3] == ":hP#");
        CHECK(sent[4] == ":GE#");
        CHECK(rig.mount->count(":Td#") == 1);
        CHECK(rig.mount->count(":Te#") == 1);
    }
    SECTION("the second :hP# reads '0' but :GE# says 00: taken, as for the first") {
        connect_rates(rig, "10.30h");
        show(rig, "nNpEW180#");
        rig.mount->refuse(":hP", "17#");
        rig.mount->set_on_command([&](const std::string& chunk) {
            if (chunk.rfind(":Te", 0) == 0) rig.mount->script(":hP", "0");  // answers '0', leaves :GE# 00
        });
        CHECK_NOTHROW(rig.driver->park());
        rig.mount->set_on_command(nullptr);
        CHECK(rig.mount->count(":Td#") == 0);
        CHECK(rig.driver->get_slewing());
    }
    SECTION("the second :hP# gets no :GE# or :GU# answer: the park fails and a stop is owed") {
        connect_rates(rig, "10.30h");
        show(rig, "nNpEW180#");
        rig.mount->refuse(":hP", "17#");
        rig.mount->set_on_command([&](const std::string& chunk) {
            if (chunk.rfind(":Te", 0) == 0) {
                rig.mount->script(":hP", "0");
                rig.mount->script(":GE", "");
                rig.mount->script(":GU", "");
            }
        });
        const auto [code, message] = thrown_by([&] { rig.driver->park(); });
        rig.mount->set_on_command(nullptr);
        rig.mount->unscript(":GE");
        rig.mount->unscript(":GU");
        CHECK(code == alpacacore::AlpacaError::DriverException);
        CHECK(contains(message, "the mount did not answer after the command"));
        CHECK(rig.mount->count(":Td#") == 0);  // the mount may have taken the park: tracking is left alone
    }
    SECTION("the second :hP# gets no answer: the AbortSlew's older stop is not repeated by the next Connect") {
        connect_rates(rig, "10.30h");
        show(rig, "pEW180#");      // a GOTO runs: the AbortSlew's stop is owed until a check verifies it
        rig.driver->abort_slew();  // the check parks on the virtual clock, so nothing verifies it
        show(rig, "nNpEW180#");
        rig.mount->refuse(":hP", "17#");
        rig.mount->set_on_command([&](const std::string& chunk) {
            if (chunk.rfind(":Te", 0) == 0) {
                rig.mount->script(":hP", "0");
                rig.mount->script(":GE", "");
                rig.mount->script(":GU", "");
            }
        });
        (void)thrown_by([&] { rig.driver->park(); });
        rig.mount->set_on_command(nullptr);
        rig.mount->unscript(":GE");
        rig.mount->unscript(":GU");
        rig.driver->set_connected(false);
        const auto stops = rig.mount->count(":Q#");
        rig.driver->set_connected(true);
        CHECK(rig.mount->count(":Q#") == stops);  // the mount may have taken the park: the old stop is not for it
    }
    SECTION("OnStep 4.x with code 17 sends no :Te#") {
        connect_rates(rig, "4.24s");
        show(rig, "nNpEW180#");
        rig.mount->refuse(":hP", "17#");
        const auto message = thrown_by([&] { rig.driver->park(); }).second;
        CHECK(contains(message, "Park refused by the mount (controller in standby)"));
        CHECK(rig.mount->count(":Te#") == 0);
        CHECK(rig.mount->count(":Td#") == 0);
        CHECK(rig.mount->count(":hP#") == 1);
    }
}

// shows_other_home_locked() is also true during this driver's own FindHome once park_home_request_ clears, since a home
// this driver took directly sets no request. That is safe because begin_motion_command_locked() already dropped the
// GOTO state the FindHome superseded, so end_goto_for_other_home_locked() has nothing to end: no "someone else" INFO
// line, Slewing follows the 'h' of the search, and AtHome reads after it.
// Falsified by: begin_motion_command_locked() keeping goto_target_ and the GOTO bound for a FindHome (the INFO line
// appears at the first 'h' frame).
TEST_CASE("OnStep home watch - this driver's own FindHome after a GOTO is not a home someone else started",
          "[onstep][telescope][snapshot][limit-stop]") {
    Rig rig;
    connect_rates(rig);
    show(rig, "NpEW180#");
    const LineCount someone_else(alpacacore::logging::LogLevel::Info, "A home that someone else started");
    rig.driver->slew_to_coordinates_async(12.0, 45.0);
    REQUIRE(rig.driver->get_slewing());  // the GOTO is under way: no frame has shown it yet
    rig.driver->find_home();             // a mount with switches: :hC#, then 'h' frames
    rig.clock.advance(seconds(3));       // the request window is over
    show(rig, "NphgEW180#");
    CHECK(rig.driver->get_slewing());
    elapse(rig, seconds(60));
    CHECK(rig.driver->get_slewing());
    show(rig, "NpHEo180#");
    CHECK_FALSE(rig.driver->get_slewing());
    CHECK(rig.driver->get_at_home());
    CHECK(someone_else.count() == 0);
}

// OnStep 4.x: a pulse guide shows 'g' with 'G', which is no home (get_slewing_locked()). A FindHome that has shown
// nothing yet and then a pulse guide frame must not count as a home that ran: the pulse guide is no sign of the
// search (note_motion_end_locked()), and the frame after it with nothing shown does not fail the home early. Its claim
// does not outlive the frame either (end_slew_claim_if_ended_locked()): a PulseGuide is accepted.
// Falsified by: note_motion_end_locked() counting 'g' with 'G' for the home ("!status.is_pulse_guide_active" dropped:
// the watch section throws "ended the home without reaching home"); end_slew_claim_if_ended_locked() the same (the
// claim section refuses the PulseGuide).
TEST_CASE("OnStep home watch - on OnStep 4.x a pulse guide is not the home running",
          "[onstep][telescope][snapshot][limit-stop]") {
    Rig rig;
    connect_rates(rig, "4.24s");
    show(rig, "NpEW180#");
    rig.driver->find_home();
    rig.clock.advance(seconds(3));  // the request window is over
    SECTION("the watch") {
        show(rig, "nNpgGEW180#");  // a pulse guide of a hand controller, no home yet
        show(rig, "nNpEW183#");    // a limit code, no 'g' or 'H': a home not seen running fails on a code at once
        const auto [code, message] = thrown_by([&] { (void)rig.driver->get_at_home(); });
        CHECK(code == alpacacore::AlpacaError::DriverException);
        CHECK(contains(message, "the mount ended the home without reaching home"));
    }
    SECTION("the claim") {
        show(rig, "NpgGEW180#");  // tracking: PulseGuide needs it
        CHECK_NOTHROW(rig.driver->pulse_guide(0, 1000));
        CHECK(rig.mount->count(":Mgn1000#") == 1);
    }
}

// OnStep 4.x has no 'h' in :GU# (Command.ino ~721): its switch home shows 'g'. checkHome() (Home.ino) leaves no frame
// between the passes or before 'H' on ESP32 (a sub-millisecond window on other boards), so Slewing follows the 'g' of
// the FindHome this driver started and watches; a frame with no 'g' and no 'H' reads false, and a plain guide 'g' with
// no such home is no slew.
// Falsified by: get_slewing_locked() returning true for the whole watch ("watched_motion_->saw_switch_home" in place
// of "status.is_guide_active": the no-'g' frame reads slewing), dropping the "status.is_guide_active" term (the 'g'
// frame reads not slewing), dropping the "watched_motion_ && ... MotionKind::Home" test (the guide section reads
// slewing), its "firmware_identified_" (the unidentified section reads slewing), or its "!onstepx_" (the OnStepX
// section reads slewing on its no-'h' frame); dropping "!status.is_pulse_guide_active" (the pulse guide section
// reads slewing).
TEST_CASE("OnStep home watch - on OnStep 4.x Slewing follows the 'g' of this driver's switch home",
          "[onstep][telescope][snapshot][limit-stop]") {
    Rig rig;
    SECTION("OnStep 4.x: 'g', no 'g', 'g', then 'H'") {
        connect_rates(rig, "4.24s");
        show(rig, "NpEW180#");
        rig.driver->find_home();
        rig.clock.advance(seconds(3));  // the request window is over
        show(rig, "nNpEW180#");         // nothing shows the home yet
        CHECK_FALSE(rig.driver->get_slewing());
        show(rig, "nNpgEW180#");  // the fast search
        CHECK(rig.driver->get_slewing());
        show(rig, "nNpEW180#");  // no 'g' and no 'H': not searching
        CHECK_FALSE(rig.driver->get_slewing());
        show(rig, "nNpgEW180#");  // the slow search
        CHECK(rig.driver->get_slewing());
        show(rig, "nNpHEo180#");
        CHECK_FALSE(rig.driver->get_slewing());
        CHECK(rig.driver->get_at_home());
    }
    SECTION("OnStep 4.x: a pulse guide ('g' plus 'G') during the watch is not a slew") {
        connect_rates(rig, "4.24s");
        show(rig, "NpEW180#");
        rig.driver->find_home();
        rig.clock.advance(seconds(3));
        show(rig, "nNpEW180#");
        show(rig, "nNpgEW180#");  // the home's own 'g'
        CHECK(rig.driver->get_slewing());
        show(rig, "nNpEW180#");    // the home ended with no 'H'; the watch lives on
        show(rig, "nNpgGEW180#");  // a PulseGuide
        CHECK_FALSE(rig.driver->get_slewing());
    }
    SECTION("OnStep 4.x: a guide 'g' with no FindHome of this driver is no slew") {
        connect_rates(rig, "4.24s");
        show(rig, "NpEW180#");
        show(rig, "nNpgEW180#");
        CHECK_FALSE(rig.driver->get_slewing());
        show(rig, "nNpEW180#");
        CHECK_FALSE(rig.driver->get_slewing());
    }
    SECTION("firmware whose version did not read: the same frames read not slewing") {
        connect_rates(rig, "");  // :GVN# gives no version: not identified as 4.x
        show(rig, "NpEW180#");
        rig.driver->find_home();
        rig.clock.advance(seconds(3));
        show(rig, "nNpgEW180#");
        show(rig, "nNpEW180#");
        CHECK_FALSE(rig.driver->get_slewing());
    }
    SECTION("OnStepX: the same frames read not slewing") {
        connect_rates(rig);
        show(rig, "NpEW180#");
        rig.driver->find_home();
        rig.clock.advance(seconds(3));
        show(rig, "nNphgEW180#");
        CHECK(rig.driver->get_slewing());
        show(rig, "nNpEW180#");
        CHECK_FALSE(rig.driver->get_slewing());
    }
}

// Bug b: a switch home stopped by a limit switch ended with ":GU# nNpvET1:3" and no 'h' or 'H'; it stayed unfailed
// until the bound. OnStepX writes the limit codes as they stand (Limits.cpp poll()), so code 3 (ERR_LIMIT_SENSE) is a
// switch holding now and the home fails at once. OnStep 4.x latches its codes: left to the bound. A switch home ending
// 'H' with code 3 standing fails on OnStepX (OnStepX before 76a6e0a8, first released in 10.30f, re-zeroes a
// limit-stopped home, so it shows 'H'); a GOTO home or 4.x with 'H' and a code stays reached. Only code 3 is a switch:
// software limits are suspended only while a home guides (Limits.cpp ~l.355), so 'H' with the horizon code 2 is a good
// home, and a switch home with no 'H' and code 2 waits for the bound. Falsified by: note_motion_end_locked() dropping
// the "switch_limit" arm for a watched switch home (the OnStepX section reads no failure), or dropping its "onstepx_"
// (the 4.x section fails at once); dropping "!switch_limit" on is_at_home (the 'H' with a limit code section reads
// home); dropping its "watched.saw_switch_home" (the GOTO home 'H' section fails); dropping its "onstepx_" (the 4.x 'H'
// section fails); dropping its code test (the 'H' with no code section fails); testing "reason != nullptr" in place of
// code 3 in "switch_limit" (the two code 2 sections fail).
TEST_CASE(
    "OnStep home watch - an OnStepX switch home that ends at a limit switch fails at once, 4.x waits for the bound",
    "[onstep][telescope][snapshot][limit-stop]") {
    Rig rig;
    SECTION("OnStepX") {
        connect_rates(rig);
        show(rig, "NpEW180#");
        rig.driver->find_home();
        show(rig, "nNphgEW180#");
        CHECK_NOTHROW(rig.driver->get_at_home());
        show(rig, "nNpEW183#");  // no 'h', no 'g', no 'H', general error 3
        const auto [code, message] = thrown_by([&] { (void)rig.driver->get_at_home(); });
        CHECK(code == alpacacore::AlpacaError::DriverException);
        CHECK(contains(message,
                       "FindHome failed: the mount ended the home without reaching home "
                       "(:GU# general error 3, at a limit switch)"));
        CHECK(thrown_by([&] { (void)rig.driver->get_slewing(); }).first == alpacacore::AlpacaError::DriverException);
    }
    SECTION("OnStepX, a stop code that does not stop a home is left to the bound") {
        connect_rates(rig);
        show(rig, "NpEW180#");
        rig.driver->find_home();
        show(rig, "nNphgEW180#");
        show(rig, "nNpEW189#");  // 9 is no limit stop
        CHECK_NOTHROW(rig.driver->get_at_home());
        CHECK_FALSE(rig.driver->get_slewing());  // nothing shows a motion; the home waits for the bound
    }
    SECTION("OnStepX, 'H' with a limit code still standing after a switch home failed (older firmware re-zeroes)") {
        connect_rates(rig);
        show(rig, "NpEW180#");
        rig.driver->find_home();
        show(rig, "nNphgEW180#");
        show(rig, "nNpHEo183#");
        const auto [code, message] = thrown_by([&] { (void)rig.driver->get_at_home(); });
        CHECK(code == alpacacore::AlpacaError::DriverException);
        CHECK(contains(message,
                       "FindHome failed: the mount ended the home on a limit stop "
                       "(:GU# general error 3, at a limit switch)"));
    }
    SECTION("OnStepX, 'H' with a software limit code (horizon, 2) after a switch home is home") {
        connect_rates(rig);
        show(rig, "NpEW180#");
        rig.driver->find_home();
        show(rig, "nNphgEW180#");
        show(rig, "nNpHEo182#");
        CHECK(rig.driver->get_at_home());
    }
    SECTION("OnStepX, a switch home with no 'H' and a software limit code (2) is left to the bound") {
        connect_rates(rig);
        show(rig, "NpEW180#");
        rig.driver->find_home();
        show(rig, "nNphgEW180#");
        show(rig, "nNpEW182#");
        CHECK_NOTHROW(rig.driver->get_at_home());
        CHECK_FALSE(rig.driver->get_slewing());
    }
    SECTION("OnStepX, 'H' with no code after a switch home is home") {
        connect_rates(rig);
        show(rig, "NpEW180#");
        rig.driver->find_home();
        show(rig, "nNphgEW180#");
        show(rig, "nNpHEo180#");
        CHECK(rig.driver->get_at_home());
    }
    SECTION("OnStepX, a GOTO home ending 'H' with a code standing stays reached") {
        connect_rates(rig);
        show(rig, "NpEW180#");
        rig.driver->find_home();
        show(rig, "nphEW180#");
        show(rig, "nNpHEo183#");
        CHECK(rig.driver->get_at_home());
    }
    SECTION("OnStep 4.x, 'H' with a code standing after a switch home stays reached") {
        connect_rates(rig, "4.24s");
        show(rig, "NpEW180#");
        rig.driver->find_home();
        show(rig, "nNpgEW180#");  // OnStep 4.x has no 'h': its home with switches shows 'g'
        show(rig, "nNpHEo183#");
        CHECK(rig.driver->get_at_home());
    }
    SECTION("OnStep 4.x latches its codes: left to the bound") {
        connect_rates(rig, "4.24s");
        show(rig, "NpEW180#");
        rig.driver->find_home();
        show(rig, "nNpgEW180#");  // OnStep 4.x has no 'h': its home with switches shows 'g'
        show(rig, "nNpEW183#");
        CHECK_NOTHROW(rig.driver->get_at_home());
        CHECK_FALSE(rig.driver->get_slewing());  // no 'g': nothing shows a search; the home waits for the bound
        elapse(rig, std::chrono::minutes(21));
        CHECK(contains(thrown_by([&] { (void)rig.driver->get_at_home(); }).second,
                       "did not finish the home within 20 minutes"));
    }
}

// Limits::errorCode() ranks a motor fault (1) above a limit switch (3) (10.30h Limits.cpp), and 10.30h
// Home::guideDone() fails a home on Mount::motorFault() (Home.cpp), so an OnStepX switch home that ends with code 1
// failed at once, as with code 3: it was left to the bound. 'H' with code 1 standing is a failed home too. Falsified
// by: note_motion_end_locked() dropping "status.general_error == kGeneralErrorMotorFault" from "switch_limit" (the
// first two sections read no failure), or the 4.x section failing when "onstepx_" is dropped from it. Before 10.30f
// the failure also re-zeroed the axes: dropping the motor-fault term from the distrust leaves the 10.30e section
// reading AtHome true after the new FindHome's stale 'H' (and sending :hC# only once).
TEST_CASE("OnStep home watch - an OnStepX switch home that ends with a motor fault fails at once",
          "[onstep][telescope][snapshot][limit-stop]") {
    Rig rig;
    SECTION("no 'H', code 1") {
        connect_rates(rig);
        show(rig, "NpEW180#");
        rig.driver->find_home();
        show(rig, "nNphgEW180#");
        CHECK_NOTHROW(rig.driver->get_at_home());
        show(rig, "nNpEW181#");
        const auto [code, message] = thrown_by([&] { (void)rig.driver->get_at_home(); });
        CHECK(code == alpacacore::AlpacaError::DriverException);
        CHECK(contains(message,
                       "FindHome failed: the mount ended the home without reaching home "
                       "(:GU# general error 1, on a motor or driver fault)"));
    }
    SECTION("'H' with code 1 standing") {
        connect_rates(rig);
        show(rig, "NpEW180#");
        rig.driver->find_home();
        show(rig, "nNphgEW180#");
        show(rig, "nNpHEo181#");
        const auto [code, message] = thrown_by([&] { (void)rig.driver->get_at_home(); });
        CHECK(code == alpacacore::AlpacaError::DriverException);
        CHECK(contains(message,
                       "FindHome failed: the mount ended the home on a limit stop "
                       "(:GU# general error 1, on a motor or driver fault)"));
    }
    SECTION("10.30e: the failed home re-zeroed the axes, so FindHome sends :hC# again and AtHome reads false") {
        connect_rates(rig, "10.30e");
        show(rig, "NpEW180#");
        rig.driver->find_home();
        show(rig, "nNphgEW180#");
        show(rig, "nNpHEo181#");
        CHECK(thrown_by([&] { (void)rig.driver->get_at_home(); }).first == alpacacore::AlpacaError::DriverException);
        rig.driver->find_home();
        CHECK(rig.mount->count(":hC#") == 2);
        show(rig, "nNpHEo180#");
        CHECK_FALSE(rig.driver->get_at_home());
    }
    SECTION("OnStep 4.x latches its codes: code 1 is left to the bound") {
        connect_rates(rig, "4.24s");
        show(rig, "NpEW180#");
        rig.driver->find_home();
        show(rig, "nNpgEW180#");
        show(rig, "nNpEW181#");
        CHECK_NOTHROW(rig.driver->get_at_home());
    }
}

// Bug c: findhomeissensorsearch was false for ever. It turns true once this connection has seen a switch home, with the
// switch search method, and is false again on a new connection.
// Falsified by: action() returning false always (the second check), or the flag surviving reset_session_state_locked()
// (the last check).
TEST_CASE("OnStep home watch - findhomeissensorsearch is true once this connection has seen a switch home",
          "[onstep][telescope][snapshot][findhome-sensor]") {
    Rig rig;
    connect_rates(rig);
    show(rig, "NpEW180#");
    CHECK(rig.driver->action("findhomeissensorsearch", "") ==
          "{\"sensor_search\":false,\"method\":\"goto_stored_home\",\"model\":\"\"}");
    rig.driver->find_home();
    show(rig, "nphEW180#");  // a home that runs as a GOTO is no switch search
    CHECK(rig.driver->action("findhomeissensorsearch", "") ==
          "{\"sensor_search\":false,\"method\":\"goto_stored_home\",\"model\":\"\"}");
    show(rig, "nNphgEW180#");
    CHECK(rig.driver->action("findhomeissensorsearch", "") ==
          "{\"sensor_search\":true,\"method\":\"home_switch_search\",\"model\":\"\"}");
    show(rig, "nNpHEo180#");
    CHECK(rig.driver->action("findhomeissensorsearch", "") ==
          "{\"sensor_search\":true,\"method\":\"home_switch_search\",\"model\":\"\"}");
    rig.driver->set_connected(false);
    rig.driver->set_connected(true);
    CHECK(rig.driver->action("findhomeissensorsearch", "") ==
          "{\"sensor_search\":false,\"method\":\"goto_stored_home\",\"model\":\"\"}");
}

// A tangent-arm or sector-gear FindHome shows 'h' with 'N' while it centres (OnStepX 10.30h Home.cpp request() sets
// HS_HOMING for the axis autoGoto, poll() ~l.334 "without a goto state") and searches no switch, so the action stays
// false. So does a mount whose flags did not read (nullopt), watched or not. The mount does move, so Slewing is true.
// Falsified by: dropping "switches_home" from the unwatched 'h' line of note_motion_end_locked() (the tangent-arm
// sections read true), or from the watched home line (the unknown-flags 'g' section reads true), or testing
// "!home_moves_one_axis_.value_or(false)" in place of "== false" (the unknown-flags sections read true).
TEST_CASE("OnStep home watch - findhomeissensorsearch ignores a tangent-arm or sector-gear centring",
          "[onstep][telescope][snapshot][findhome-sensor]") {
    Rig rig(false);
    const std::string no = "{\"sensor_search\":false,\"method\":\"goto_stored_home\",\"model\":\"\"}";
    SECTION("a tangent arm: 'h' with no GOTO") {
        {
            std::lock_guard<std::mutex> lock(rig.mount->mutex);
            rig.mount->gxef = "1";
        }
        connect_rates(rig);
        show(rig, "NpEW180#");
        rig.driver->find_home();
        rig.clock.advance(seconds(3));  // the request window is over
        show(rig, "nNphEW180#");
        CHECK(rig.driver->get_slewing());
        CHECK(rig.driver->action("findhomeissensorsearch", "") == no);
    }
    SECTION("a sector gear: 'h' with no GOTO from a hand controller") {
        {
            std::lock_guard<std::mutex> lock(rig.mount->mutex);
            rig.mount->gxeg = "1";
        }
        connect_rates(rig);
        show(rig, "nNphEW180#");
        CHECK(rig.driver->action("findhomeissensorsearch", "") == no);
    }
    SECTION("flags that did not read: 'h' with no GOTO") {
        {
            std::lock_guard<std::mutex> lock(rig.mount->mutex);
            rig.mount->gxef = "x";
        }
        connect_rates(rig);
        show(rig, "nNphEW180#");
        CHECK(rig.driver->action("findhomeissensorsearch", "") == no);
    }
    SECTION("flags that did not read: a watched FindHome showing 'g'") {
        {
            std::lock_guard<std::mutex> lock(rig.mount->mutex);
            rig.mount->gxef = "x";
        }
        connect_rates(rig);
        show(rig, "NpEW180#");
        rig.driver->find_home();  // reads the flags again: still unknown, so watched
        show(rig, "nNpgEW180#");
        CHECK(rig.driver->action("findhomeissensorsearch", "") == no);
    }
}

// findhomeissensorsearch also turns true for a home from a hand controller or another program (an 'h' frame with no
// GOTO and no FindHome of this driver). 'g' with no GOTO is a plain MoveAxis or pulse guide too, so alone it does not.
// Falsified by: setting the flag only inside a watched FindHome (the 'h' section reads false), or setting it from
// "status.is_guide_active" with no watch (the MoveAxis 'g' section reads true).
TEST_CASE("OnStep home watch - findhomeissensorsearch follows 'h' from a hand controller, not a guide 'g'",
          "[onstep][telescope][snapshot][findhome-sensor]") {
    Rig rig;
    connect_rates(rig);
    show(rig, "NpEW180#");
    const std::string no = "{\"sensor_search\":false,\"method\":\"goto_stored_home\",\"model\":\"\"}";
    const std::string yes = "{\"sensor_search\":true,\"method\":\"home_switch_search\",\"model\":\"\"}";
    SECTION("a hand controller's home shows 'h'") {
        show(rig, "nNphEW180#");
        CHECK(rig.driver->get_slewing());
        CHECK(rig.driver->action("findhomeissensorsearch", "") == yes);
    }
    SECTION("a 'g' with no GOTO is no home") {
        show(rig, "nNpgEW180#");
        CHECK(rig.driver->action("findhomeissensorsearch", "") == no);
    }
}

// OnStepX released 10.30e and earlier re-zeroes the axes at home where a switch home that did not finish stopped them
// (:Q# ends the search, Guide::poll() ends it, Home::guideDone() calls reset(): 10.30e Home.cpp ~l.172), and
// Mount::isHome() is position only, so :GU# shows 'H' for a mount that stopped part way. Upstream 76a6e0a8 (first
// released in 10.30f) drops the coordinate trust and no longer resets on an abort, so 'H' is not shown there. From the
// firmware before it, AtHome reads false after an AbortSlew that stopped a switch home, and FindHome sends :hC# again
// even though the frame shows 'H'; a home that completes trusts the position again.
// Falsified by: abort_slew() dropping the distrust_home_position_locked() call (the 10.30e sections read AtHome
// true); get_at_home() dropping "&& !home_position_untrusted_" (the same); find_home() dropping
// "!home_position_untrusted_" from its early return (the :hC# count stays 1); the success branch of the home watch
// dropping "home_position_untrusted_ = false" (the last check of the first section); dropping the early return on
// "home_position_untrusted_ && !watched.saw_motion" (the stale 'H' after the new FindHome ends the watch, so the home
// that follows leaves AtHome false: the last check of the first section and of the limit-stop case below); dropping the
// watched or the frame term of "stops_switch_home" (the sense-offset section, the frame-only section); testing
// home_rezeroed_on_stop_ in no place (the 10.30h section reads AtHome false); the distrust requiring every stop to
// succeed again ("&& stop_error.empty()": the failed-:Qn# section reads AtHome true), or a :Q# that failed leaving the
// position alone (distrusting only when the :Q# write went out: the failed-:Q# section reads AtHome true).
TEST_CASE(
    "OnStep home watch - an aborted switch home on OnStepX before 10.30f leaves AtHome false until a home completes",
    "[onstep][telescope][snapshot][limit-stop]") {
    Rig rig;
    SECTION("10.30e: a watched home that showed the search") {
        connect_rates(rig, "10.30e");
        show(rig, "NpEW180#");
        rig.driver->find_home();
        REQUIRE(rig.mount->count(":hC#") == 1);
        show(rig, "nNphgEW180#");
        rig.driver->abort_slew();
        show(rig, "nNpHEo180#");  // re-zeroed where it stopped
        CHECK_FALSE(rig.driver->get_at_home());
        rig.driver->find_home();
        CHECK(rig.mount->count(":hC#") == 2);
        show(rig, "nNpHEo180#");  // the stale 'H' the abort left, before the new home shows
        CHECK_FALSE(rig.driver->get_at_home());
        show(rig, "nNphgEW180#");
        CHECK_FALSE(rig.driver->get_at_home());
        show(rig, "nNpHEo180#");
        CHECK(rig.driver->get_at_home());
    }
    SECTION("10.30e: a watched home in the move to the sense offset, where :GU# shows nothing") {
        connect_rates(rig, "10.30e");
        show(rig, "NpEW180#");
        rig.driver->find_home();
        show(rig, "nNphgEW180#");
        show(rig, "nNpEW180#");
        rig.driver->abort_slew();
        show(rig, "nNpHEo180#");
        CHECK_FALSE(rig.driver->get_at_home());
    }
    SECTION("10.30e: a frame that shows the search, no watch (a home from a hand controller)") {
        connect_rates(rig, "10.30e");
        show(rig, "NpEW180#");
        show(rig, "nNphEW180#");
        rig.driver->abort_slew();
        show(rig, "nNpHEo180#");
        CHECK_FALSE(rig.driver->get_at_home());
    }
    SECTION("10.30e: an abort of a GOTO or of an idle mount leaves AtHome alone") {
        connect_rates(rig, "10.30e");
        show(rig, "NpHEo180#");
        rig.driver->abort_slew();
        CHECK(rig.driver->get_at_home());
    }
    SECTION("10.30h: the same sequence is not masked") {
        connect_rates(rig, "10.30h");
        show(rig, "NpEW180#");
        rig.driver->find_home();
        show(rig, "nNphgEW180#");
        rig.driver->abort_slew();
        show(rig, "nNpHEo180#");
        CHECK(rig.driver->get_at_home());
        rig.driver->find_home();
        CHECK(rig.mount->count(":hC#") == 1);  // at home: FindHome sends nothing
    }
    SECTION("the version rule: no patch letter and an unparseable OnStepX version count as before 10.30f") {
        const auto aborted_home_reads_at_home = [&rig](const char* version) {
            connect_rates(rig, version);
            show(rig, "NpEW180#");
            rig.driver->find_home();
            show(rig, "nNphgEW180#");
            rig.driver->abort_slew();
            show(rig, "nNpHEo180#");
            const bool at_home = rig.driver->get_at_home();
            rig.driver->set_connected(false);
            return at_home;
        };
        CHECK_FALSE(aborted_home_reads_at_home("10.30"));
        CHECK_FALSE(aborted_home_reads_at_home("10.30ff"));  // does not parse
        CHECK_FALSE(aborted_home_reads_at_home("10x"));
        CHECK_FALSE(aborted_home_reads_at_home("10.30e"));
        CHECK(aborted_home_reads_at_home("10.30f"));
        CHECK(aborted_home_reads_at_home("10.31"));
        CHECK(aborted_home_reads_at_home("11.0"));
    }
    SECTION("10.30e: a :Q# that went out distrusts the position although another stop failed") {
        connect_rates(rig, "10.30e");
        show(rig, "NpEW180#");
        rig.driver->find_home();
        show(rig, "nNphgEW180#");
        {
            const ThrowAtLog at("CMD :Qn#", [] { throw std::runtime_error("lost"); });
            CHECK(contains(thrown_by([&] { rig.driver->abort_slew(); }).second, "AbortSlew stop failed: lost"));
        }
        show(rig, "nNpHEo180#");
        CHECK_FALSE(rig.driver->get_at_home());
    }
    SECTION("10.30e: a :Q# that failed distrusts the position too") {
        connect_rates(rig, "10.30e");
        show(rig, "NpEW180#");
        rig.driver->find_home();
        show(rig, "nNphgEW180#");
        {
            const ThrowAtLog at("CMD :Q#", [] { throw std::runtime_error("lost"); });
            CHECK(contains(thrown_by([&] { rig.driver->abort_slew(); }).second, "AbortSlew stop failed: lost"));
        }
        show(rig, "nNpHEo180#");
        CHECK_FALSE(rig.driver->get_at_home());  // the failed write may still have reached the mount
    }
    SECTION("10.30e: a reconnect forgets it") {
        connect_rates(rig, "10.30e");
        show(rig, "NpEW180#");
        rig.driver->find_home();
        show(rig, "nNphgEW180#");
        rig.driver->abort_slew();
        rig.driver->set_connected(false);
        connect_rates(rig, "10.30e");
        show(rig, "NpHEo180#");
        CHECK(rig.driver->get_at_home());
    }
}

// A switch home a limit switch stopped is a failed home on OnStepX; before 10.30f it also re-zeroed the axes there,
// so AtHome reads false after the failure is raised and FindHome sends :hC# again.
// Falsified by: note_motion_end_locked() dropping distrust_home_position_locked() for the limit-stopped home (AtHome
// reads true, FindHome sends nothing); on 10.30h the same drop is invisible, but the 10.30h section fails when
// home_rezeroed_on_stop_ is ignored.
TEST_CASE("OnStep home watch - a limit-stopped switch home on OnStepX before 10.30f leaves AtHome false",
          "[onstep][telescope][snapshot][limit-stop]") {
    Rig rig;
    SECTION("10.30e: 'H' with code 3 after the search") {
        connect_rates(rig, "10.30e");
        show(rig, "NpEW180#");
        rig.driver->find_home();
        show(rig, "nNphgEW180#");
        show(rig, "nNpHEo183#");
        CHECK(contains(thrown_by([&] { (void)rig.driver->get_at_home(); }).second, "limit stop"));
        rig.driver->find_home();  // the failure is gone with the new command
        CHECK(rig.mount->count(":hC#") == 2);
        show(rig, "nNpHEo180#");
        CHECK_FALSE(rig.driver->get_at_home());  // the first frame after the command; still the re-zeroed one
        show(rig, "nNphgEW180#");
        show(rig, "nNpHEo180#");
        CHECK(rig.driver->get_at_home());  // the home that ran ends the watch and trusts the position
    }
    SECTION("10.30e: code 3 and no 'H'") {
        connect_rates(rig, "10.30e");
        show(rig, "NpEW180#");
        rig.driver->find_home();
        show(rig, "nNphgEW180#");
        show(rig, "nNpEW183#");
        CHECK(thrown_by([&] { (void)rig.driver->get_at_home(); }).first == alpacacore::AlpacaError::DriverException);
        rig.driver->find_home();
        CHECK(rig.mount->count(":hC#") == 2);
        show(rig, "nNpHEo180#");
        CHECK_FALSE(rig.driver->get_at_home());
    }
    SECTION("10.30h: the failure only") {
        connect_rates(rig, "10.30h");
        show(rig, "NpEW180#");
        rig.driver->find_home();
        show(rig, "nNphgEW180#");
        show(rig, "nNpHEo183#");
        CHECK(thrown_by([&] { (void)rig.driver->get_at_home(); }).first == alpacacore::AlpacaError::DriverException);
        show(rig, "nNpHEo180#");
        rig.driver->find_home();
        CHECK(rig.mount->count(":hC#") == 1);  // at home: nothing to send
    }
}

// #4108: OnStepX before upstream 76a6e0a8 (10.30e and earlier) shows nothing in :GU# while the axes move on to the
// sense offset after the switches, and a limit switch that holds then shows code 3. note_motion_end_locked() reads the
// frames of that move by the switch_limit rule: a frame with no 'h', no 'g' and no code is not an end (the home is left
// to its bound), and the first one with code 3 fails the home at once, since the watch saw the switches. 10.30h shows
// 'h' while the axes move (Home.cpp guideDone() keeps HS_HOMING for the finishing move) and drops it when the move
// stops (Home::poll() sets HS_NONE), so in both versions the end frame with code 3 and no 'h' fails the home at once.
// Falsified by: note_motion_end_locked() dropping
// "kGeneralErrorLimitSense" from "switch_limit" (the code 3 frame fails no home), or ending a home that saw the
// switches on a frame with no code (": switch_limit" in the failure condition made true: the frame before the code
// reads a failure).
TEST_CASE("OnStep home watch - a code 3 frame in the sense-offset move after the switches fails the home",
          "[onstep][telescope][snapshot][limit-stop]") {
    Rig rig;
    for (const char* version : {"10.30e", "10.30h"}) {
        CAPTURE(version);
        rig.driver->set_connected(false);
        connect_rates(rig, version);
        show(rig, "NpEW180#");
        rig.driver->find_home();
        show(rig, "nNphgEW180#");  // the switches
        // the sense-offset move, no code: not an end, left to the bound (10.30h still shows 'h' while the axes move)
        show(rig, std::string(version) == "10.30h" ? "nNphEW180#" : "nNpEW180#");
        CHECK_NOTHROW(rig.driver->get_at_home());
        show(rig, "nNpEW183#");  // the switch holds: the home failed
        const auto [code, message] = thrown_by([&] { (void)rig.driver->get_at_home(); });
        CHECK(code == alpacacore::AlpacaError::DriverException);
        CHECK(contains(message,
                       "FindHome failed: the mount ended the home without reaching home "
                       "(:GU# general error 3, at a limit switch)"));
    }
}
