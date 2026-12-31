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

// The one correcting GOTO after an Alt/Az slew that OnStepX tracked: when it is sent and how it fails.

#include <alpacacore/telescope_driver.h>
#include <alpacacore/util/error_handling.h>

#include <atomic>
#include <catch2/catch_approx.hpp>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <mutex>
#include <string>
#include <thread>
#include <utility>

#include "catch2_compat.h"
#include "driver_rig.h"
#include "onstep_telescope_rig.h"

using Catch::Approx;

namespace {

using alpacacore::test::thrown_by;
using alpacacore::test::onstep_telescope::connect_rates;
using alpacacore::test::onstep_telescope::contains;
using alpacacore::test::onstep_telescope::elapse;
using alpacacore::test::onstep_telescope::index_of;
using alpacacore::test::onstep_telescope::Rig;
using alpacacore::test::onstep_telescope::show;
using alpacacore::test::onstep_telescope::synchronous_call;
using std::chrono::milliseconds;
using std::chrono::seconds;

constexpr double kSiderealHoursPerSecondAltAz = 1.00273790935 / 3600.0;

// The :Sr/:Sd target the mount holds (the last GOTO's).
std::pair<double, double> mount_target(Rig& rig) {
    std::lock_guard<std::mutex> lock(rig.mount->mutex);
    return {rig.mount->target_ra, rig.mount->target_dec};
}

// A rig that follows the firmware's GOTO (ScriptedOnStep::follow_goto), connected with Tracking off. `first` makes the
// next GOTO the first after a boot (OnStepX turns tracking on for it). The mount's Alt/Az start where a GOTO that held
// its RA ends: 660 arcsec low and 540 arcsec east of Alt 40, Az 0.
void altaz_rig(Rig& rig, bool first = true) {
    connect_rates(rig);
    show(rig, "nNpEW180#");
    rig.mount->follow_goto = true;
    rig.mount->first_goto_tracks = first;
    rig.mount->set_alt_az("+39*49#", "000*09#");
    rig.mount->clear_log();
}

// The first GOTO of an Alt/Az slew ends on its RA, tracking: the tick that sees it sends :ST0# and the correction.
void land_first_goto(Rig& rig) {
    const auto [ra, dec] = mount_target(rig);
    REQUIRE(rig.tick());  // the GOTO runs
    elapse(rig, seconds(30));
    rig.mount->set_position(ra, dec);
    rig.mount->end_goto();
    REQUIRE(rig.tick());
}

// A synchronous SlewToAltAz, its wait stepped on the rig's clock.
void synchronous_slew_alt_az(Rig& rig) {
    synchronous_call(rig, [&] { rig.driver->slew_to_alt_az(40.0, 0.0); });
}

}  // namespace

// OnStepX turns tracking on for the first GOTO after a boot or a home reset (Goto.cpp, firstGoto), and an Alt/Az GOTO
// holds the RA converted when its :MS# went out, so after the :ST0# the mount sits 0.15-0.2 degrees from the Alt/Az on
// a long slew. The driver reads the Alt/Az then, converts the request again at the current time and sends one more
// GOTO, which runs untracked. The frame the tick publishes shows that GOTO (Slewing, tracking off) itself: the hold
// window is run out before it is read, so a frame that did not carry it would read idle.
// Falsified by: finish_slew_tracking_locked() not calling send_alt_az_correction_locked() (no second :MS#);
// send_alt_az_correction_locked() reusing the RA of the first :MS# instead of converting at the current time;
// finish_slew_if_ended_locked() not setting is_slewing in the frame (Slewing reads false once the hold has run out);
// its frame keeping tracking on (the tracking read); send_goto_locked() not judging the correction in hour angle (the
// last check: a far miss :Q#).
TEST_CASE("OnStep Alt/Az correction - the first GOTO after a boot gets one correcting GOTO",
          "[onstep][telescope][snapshot][altaz-correction]") {
    Rig rig;
    altaz_rig(rig);
    rig.driver->slew_to_alt_az_async(40.0, 0.0);
    const auto first = mount_target(rig);
    land_first_goto(rig);

    const auto commands = rig.mount->commands();
    const auto st0 = index_of(commands, ":ST0#");
    const auto second_ms = index_of(commands, ":MS#", st0);
    REQUIRE(second_ms < commands.size());
    CHECK(index_of(commands, ":GA#") < st0);  // the Alt/Az the end tick read, not a new read after the stop
    CHECK(rig.mount->count(":MS#") == 2);
    CHECK(rig.mount->count(":Sd") == 2);  // the correction sends its own Dec target too
    CHECK(rig.mount->count(":ST0#") == 1);
    const auto second = mount_target(rig);
    // 30 s of sidereal time later
    CHECK(std::remainder(second.first - first.first, 24.0) == Approx(30.0 * kSiderealHoursPerSecondAltAz).margin(2e-4));
    CHECK(second.second == Approx(first.second).margin(1e-3));

    rig.clock.advance(seconds(3));  // the hold window has run out: the frame itself says it
    CHECK(rig.driver->get_slewing());
    CHECK_FALSE(rig.driver->get_tracking());

    elapse(rig, seconds(5));  // the correction runs, untracked, and ends on its hour angle
    rig.mount->set_alt_az("+40*00#", "000*00#");
    rig.mount->set_position(second.first + 5.0 * kSiderealHoursPerSecondAltAz, second.second);
    rig.mount->end_goto();
    REQUIRE(rig.tick());
    CHECK_NOTHROW(rig.driver->get_slewing());
    CHECK_FALSE(rig.driver->get_slewing());
    CHECK_FALSE(rig.driver->get_tracking());
    CHECK(rig.mount->count(":MS#") == 2);  // one correction, never a loop
    CHECK(rig.mount->count(":ST0#") == 1);
    CHECK(rig.mount->count(":Q#") == 0);
}

// Only the first GOTO after a boot is tracked by the firmware; any other Alt/Az slew ends untracked and gets neither
// the :ST0# nor a correction, however far it ended.
// Falsified by: finish_slew_tracking_locked() sending the correction for an end frame that shows tracking off (a
// second :MS#), or alt_az_correction_ being set for a slew that owes no :ST0# and sent whatever the tracking.
TEST_CASE("OnStep Alt/Az correction - a second Alt/Az slew is not corrected",
          "[onstep][telescope][snapshot][altaz-correction]") {
    Rig rig;
    altaz_rig(rig, /*first=*/false);
    rig.driver->slew_to_alt_az_async(40.0, 0.0);
    const auto target = mount_target(rig);
    REQUIRE(rig.tick());
    elapse(rig, seconds(30));
    rig.mount->set_position(target.first + 30.0 * kSiderealHoursPerSecondAltAz, target.second);
    rig.mount->end_goto();
    REQUIRE(rig.tick());
    CHECK(rig.mount->count(":ST0#") == 0);
    CHECK(rig.mount->count(":MS#") == 1);
    CHECK_NOTHROW(rig.driver->get_slewing());
    CHECK_FALSE(rig.driver->get_slewing());
}

// A failed Alt/Az read after the :ST0# (the link is up) does not skip the correction: it is sent without the 60 arcsec
// check, Slewing stays true until it lands, and the end is no error.
// Falsified by: send_alt_az_correction_locked() returning false when the Alt/Az read fails (no second :MS#).
TEST_CASE("OnStep Alt/Az correction - a failed Alt/Az read still sends the correction",
          "[onstep][telescope][snapshot][altaz-correction]") {
    Rig rig;
    altaz_rig(rig);
    rig.mount->garble_altaz = true;
    rig.driver->slew_to_alt_az_async(40.0, 0.0);
    land_first_goto(rig);
    CHECK(rig.mount->count(":ST0#") == 1);
    CHECK(rig.mount->count(":MS#") == 2);
    rig.clock.advance(seconds(3));  // the hold window has run out
    CHECK(rig.driver->get_slewing());

    const auto second = mount_target(rig);
    elapse(rig, seconds(5));
    rig.mount->set_position(second.first + 5.0 * kSiderealHoursPerSecondAltAz, second.second);
    rig.mount->end_goto();
    REQUIRE(rig.tick());
    CHECK_NOTHROW(rig.driver->get_slewing());
    CHECK_FALSE(rig.driver->get_slewing());
    CHECK(rig.mount->count(":MS#") == 2);
}

// A landing within kAltAzCorrectionSkipArcsec (60 arcsec) on both axes sends the :ST0# and nothing more; 61 arcsec on
// either axis is corrected. The azimuth is measured on the sky (times cos of the requested altitude): near the zenith a
// raw azimuth difference far over 60 arcsec is a landing within it.
// Falsified by: send_alt_az_correction_locked() not comparing against kAltAzCorrectionSkipArcsec (the first two
// sections send a second :MS#) or comparing only one axis (the 61 arcsec ones), or not scaling the azimuth by
// cos(altitude) (the "near the zenith" section sends a second :MS#, the 40 degree azimuth ones go the other way).
TEST_CASE("OnStep Alt/Az correction - a landing within 60 arcsec is not corrected",
          "[onstep][telescope][snapshot][altaz-correction]") {
    Rig rig;
    altaz_rig(rig);
    const auto run = [&](const char* alt, const char* az, double request_alt = 40.0) {
        rig.mount->set_alt_az(alt, az);
        rig.driver->slew_to_alt_az_async(request_alt, 0.0);
        land_first_goto(rig);
    };
    SECTION("on the request") {
        run("+40*00#", "000*00#");
        CHECK(rig.mount->count(":ST0#") == 1);
        CHECK(rig.mount->count(":MS#") == 1);
        CHECK_FALSE(rig.driver->get_slewing());
    }
    SECTION("60 arcsec low and 60 arcsec east") {
        run("+39*59#", "000*01'18#");  // 78 arcsec of azimuth, 59.8 on the sky at 40 degrees
        CHECK(rig.mount->count(":ST0#") == 1);
        CHECK(rig.mount->count(":MS#") == 1);
    }
    SECTION("61 arcsec low is corrected") {
        run("+39*58'59#", "000*00#");
        CHECK(rig.mount->count(":MS#") == 2);
    }
    SECTION("61 arcsec in azimuth, across north, is corrected") {
        run("+40*00#", "359*58'41#");  // 79 arcsec of azimuth, 60.5 on the sky at 40 degrees
        CHECK(rig.mount->count(":MS#") == 2);
    }
    SECTION("near the zenith, 600 arcsec of azimuth is 52 on the sky and is not corrected") {
        run("+85*00#", "000*10#", 85.0);
        CHECK(rig.mount->count(":ST0#") == 1);
        CHECK(rig.mount->count(":MS#") == 1);
    }
    SECTION("near the zenith, 700 arcsec of azimuth is 61 on the sky and is corrected") {
        run("+85*00#", "000*11'40#", 85.0);
        CHECK(rig.mount->count(":MS#") == 2);
    }
}

// A correction the mount refuses (the :MS# digit) is kept for the client like a GOTO the driver stopped: Slewing
// raises it, with the arcsec the mount is off, until the next motion command.
// Falsified by: send_alt_az_correction_locked() swallowing the refusal (Slewing reads false, no error), or keeping it
// without the distance; stop_goto_locked()-style stops being sent for it (:Q#).
TEST_CASE("OnStep Alt/Az correction - a refused correction is raised by Slewing until the next command",
          "[onstep][telescope][snapshot][altaz-correction]") {
    Rig rig;
    altaz_rig(rig);
    rig.driver->slew_to_alt_az_async(40.0, 0.0);
    {
        std::lock_guard<std::mutex> lock(rig.mount->mutex);
        rig.mount->ms_reply = "1";  // below the horizon limit: refused from here on
    }
    land_first_goto(rig);
    CHECK(rig.mount->count(":MS#") == 2);
    const auto [code, message] = thrown_by([&] { (void)rig.driver->get_slewing(); });
    CHECK(code == alpacacore::AlpacaError::DriverException);
    CHECK(contains(message, "Alt/Az GOTO correction refused"));
    CHECK(contains(message, "below the horizon limit"));
    CHECK(contains(message, "arcsec from the requested Alt/Az"));
    CHECK(thrown_by([&] { (void)rig.driver->get_slewing(); }).first == alpacacore::AlpacaError::DriverException);
    CHECK(rig.mount->count(":Q#") == 0);
    {
        std::lock_guard<std::mutex> lock(rig.mount->mutex);
        rig.mount->ms_reply = "0";
    }
    rig.mount->set_alt_az("+40*00#", "000*00#");
    rig.mount->follow_goto = false;
    rig.driver->slew_to_alt_az_async(40.0, 0.0);  // a new motion command ends the kept failure
    CHECK_NOTHROW(rig.driver->get_slewing());
}

// A correction :MS# that gets no reply before its timeout is sent :Q# (the mount may have started it) and kept as a
// failure, not a refusal: Slewing raises "failed", the :MS# is not sent again.
// Falsified by: send_alt_az_correction_locked() naming a timeout "refused" (the text check), or send_goto_locked() not
// sending :Q# after the correction's silent :MS#, or the correction being retried (the :MS# count).
TEST_CASE("OnStep Alt/Az correction - a correction with no reply fails and is not retried",
          "[onstep][telescope][snapshot][altaz-correction]") {
    Rig rig;
    altaz_rig(rig);
    rig.driver->slew_to_alt_az_async(40.0, 0.0);
    {
        std::lock_guard<std::mutex> lock(rig.mount->mutex);
        rig.mount->ms_reply = "";  // no digit before the reply timeout
    }
    land_first_goto(rig);
    CHECK(rig.mount->count(":MS#") == 2);
    CHECK(rig.mount->count(":Q#") == 1);
    const auto [code, message] = thrown_by([&] { (void)rig.driver->get_slewing(); });
    CHECK(code == alpacacore::AlpacaError::DriverException);
    CHECK(contains(message, "Alt/Az GOTO correction failed"));
    CHECK_FALSE(contains(message, "refused"));
    CHECK(contains(message, "arcsec from the requested Alt/Az"));
    CHECK(rig.mount->count(":MS#") == 2);
}

// A refused :ST0# (the mount still tracks) sends no correction: it would run tracked. The refusal is kept for the
// client (#3806), so Slewing raises it.
// Falsified by: finish_slew_tracking_locked() calling the correction on the refused-stop path (a second :MS#).
TEST_CASE("OnStep Alt/Az correction - a refused :ST0# sends no correction",
          "[onstep][telescope][snapshot][altaz-correction]") {
    Rig rig;
    altaz_rig(rig);
    rig.mount->refuse(":ST0#", "22#");  // any code: the driver does not read it here
    rig.driver->slew_to_alt_az_async(40.0, 0.0);
    land_first_goto(rig);
    CHECK(rig.mount->count(":ST0#") == 1);
    CHECK(rig.mount->count(":MS#") == 1);
    CHECK(rig.driver->get_tracking());
    const auto [code, message] = thrown_by([&] { (void)rig.driver->get_slewing(); });
    CHECK(code == alpacacore::AlpacaError::DriverException);
    CHECK(contains(message, "Tracking stop after the GOTO (the firmware turned tracking on) was refused"));
}

// A first GOTO a limit stops short of its target (a stop code, 1.5 degrees off) fails the slew and gets no correction
// toward the same target. The poll never saw the GOTO running, so the far-miss check does not judge it.
// Falsified by: fail_watched_motion_locked() not clearing alt_az_correction_ (a second :MS#).
TEST_CASE("OnStep Alt/Az correction - a GOTO stopped by a stop code is not corrected",
          "[onstep][telescope][snapshot][altaz-correction]") {
    Rig rig;
    altaz_rig(rig);
    rig.driver->slew_to_alt_az_async(40.0, 0.0);
    const auto [ra, dec] = mount_target(rig);
    rig.mount->set_position(ra + 0.1, dec);  // 1.5 degrees short
    rig.mount->set_status("NpEW187#");       // stopped by the meridian limit, tracking
    REQUIRE(rig.tick());
    elapse(rig, seconds(1));
    CHECK(rig.mount->count(":MS#") == 1);
    CHECK(thrown_by([&] { (void)rig.driver->get_slewing(); }).first == alpacacore::AlpacaError::DriverException);
}

// AbortSlew ends the request: before the first GOTO lands, and during the correction (no further :MS#).
// Falsified by: abort_slew() not clearing alt_az_correction_ (begin_motion_command_locked()) so its :ST0# is followed
// by a correction (the first section), or the tick sending another GOTO after the abort (the second).
TEST_CASE("OnStep Alt/Az correction - AbortSlew sends no correction",
          "[onstep][telescope][snapshot][altaz-correction]") {
    Rig rig;
    altaz_rig(rig);
    rig.driver->slew_to_alt_az_async(40.0, 0.0);
    SECTION("while the first GOTO runs") {
        REQUIRE(rig.tick());
        rig.driver->abort_slew();
        rig.mount->end_goto();
        REQUIRE(rig.tick());
        elapse(rig, seconds(1));
        CHECK(rig.mount->count(":MS#") == 1);
    }
    SECTION("while the correction runs") {
        land_first_goto(rig);
        REQUIRE(rig.mount->count(":MS#") == 2);
        rig.driver->abort_slew();
        rig.mount->end_goto();
        REQUIRE(rig.tick());
        elapse(rig, seconds(1));
        CHECK(rig.mount->count(":MS#") == 2);
        CHECK(rig.mount->count(":Q#") >= 1);
    }
}

// A client Tracking write, a Park or a disconnect during the first GOTO ends the request with the :ST0# it belongs to.
// Falsified by: set_tracking() not clearing untrack_after_slew_ (the first section: a :ST0# and a correction after the
// client's write).
TEST_CASE("OnStep Alt/Az correction - a Tracking write, a Park or a disconnect ends the request",
          "[onstep][telescope][snapshot][altaz-correction]") {
    Rig rig;
    altaz_rig(rig);
    rig.driver->slew_to_alt_az_async(40.0, 0.0);
    REQUIRE(rig.tick());
    SECTION("a Tracking write") {
        rig.driver->set_tracking(true);
        land_first_goto(rig);
    }
    SECTION("a Park") {
        rig.mount->end_goto();
        rig.driver->park();
        rig.mount->set_status("nIEW180#");
        REQUIRE(rig.tick());
        rig.mount->set_status("nNPEW180#");
        REQUIRE(rig.tick());
    }
    SECTION("a disconnect and a reconnect") {
        rig.driver->set_connected(false);
        rig.driver->set_connected(true);
        REQUIRE(rig.driver->get_connected());
        rig.mount->set_status("NpEW180#");
        REQUIRE(rig.tick());
        elapse(rig, seconds(1));
    }
    CHECK(rig.mount->count(":MS#") == 1);
    CHECK(rig.mount->count(":ST0#") == 0);
}

// A synchronous SlewToAltAz waits for both GOTOs and returns at the requested Alt/Az. Each GOTO has its own bound: the
// two run 62 s each, past the 120 s floor of the first, and the wait is not failed at 120 s.
// The first GOTO's end is seen by a poll tick, which sends the correction inside the wait's one call.
// Falsified by: wait_for_condition_locked() measuring from its own start instead of the current goto_deadline_ (the
// call fails with "did not end within 120 s").
TEST_CASE("OnStep Alt/Az correction - a synchronous SlewToAltAz waits for the correction, under its own bound",
          "[onstep][telescope][snapshot][altaz-correction]") {
    Rig rig;
    altaz_rig(rig);
    std::atomic<int> gotos{0};
    std::atomic<std::int64_t> started_ns{0};
    const auto now_ns = [&] {
        return std::chrono::duration_cast<std::chrono::nanoseconds>(rig.clock.now().time_since_epoch()).count();
    };
    rig.mount->set_on_command([&](const std::string& chunk) {
        if (chunk.rfind(":MS", 0) != 0) return;
        started_ns = now_ns();
        if (gotos.fetch_add(1) == 1) rig.mount->set_alt_az("+40*00#", "000*00#");  // the correction lands
    });
    std::string failure = "did not return";
    std::atomic<bool> done{false};
    std::thread slew([&] {
        failure = thrown_by([&] { rig.driver->slew_to_alt_az(40.0, 0.0); }).second;
        done = true;
    });
    auto last_tick = rig.clock.now();
    int ended = 0;  // the GOTO whose end the mount has shown
    const auto give_up = std::chrono::steady_clock::now() + seconds(60);
    while (!done.load() && std::chrono::steady_clock::now() < give_up) {
        if (!rig.clock.wait_for_waiters(1, milliseconds(50))) continue;
        const int running = gotos.load();
        if (running > ended && now_ns() - started_ns.load() >= std::chrono::nanoseconds(seconds(62)).count()) {
            // The GOTO ends while the wait sleeps, and the poll tick is first to see it: the correction goes out
            // from the tick, inside the wait's one call.
            const auto [ra, dec] = mount_target(rig);
            rig.mount->set_position(ra + (running == 2 ? 62.0 * kSiderealHoursPerSecondAltAz : 0.0), dec);
            rig.mount->end_goto();
            ended = running;
            (void)rig.tick(false);
            last_tick = rig.clock.now();
        } else if (rig.clock.now() - last_tick >= seconds(29)) {  // a frame no tick refreshes for 30 s is a lost link
            (void)rig.tick(false);
            last_tick = rig.clock.now();
        }
        rig.clock.advance(milliseconds(250));
        (void)rig.clock.wait_for_woken_settled(seconds(5));
    }
    slew.join();
    rig.mount->set_on_command(nullptr);
    INFO(failure);
    REQUIRE(done.load());
    CHECK(failure.empty());
    CHECK(rig.mount->count(":MS#") == 2);
    CHECK(rig.mount->count(":ST0#") == 1);
    CHECK(rig.mount->count(":Q#") == 0);
    CHECK_NOTHROW(rig.driver->get_slewing());
    CHECK_FALSE(rig.driver->get_slewing());
    CHECK_FALSE(rig.driver->get_tracking());
}

// A synchronous SlewToAltAz whose own wait read sees the first GOTO end (no poll tick) sends the correction itself,
// shows it as Slewing in the frame it writes, and waits on for it: the call returns once the correction lands.
// Falsified by: wait_for_slew_complete_locked() leaving its loop when finish_slew_tracking_from_frame_locked() started
// the correction (the call returns before the second GOTO lands: ended stays 1);
// finish_slew_tracking_from_frame_locked() passing the polled frame's Alt/Az to finish_slew_tracking_locked() (no :GA#
// between the :ST0# and the second :MS#).
TEST_CASE("OnStep Alt/Az correction - a synchronous SlewToAltAz sends the correction from its own wait read",
          "[onstep][telescope][snapshot][altaz-correction]") {
    Rig rig;
    altaz_rig(rig);
    std::atomic<int> gotos{0};
    rig.mount->set_on_command([&](const std::string& chunk) {
        if (chunk.rfind(":MS", 0) != 0) return;
        if (gotos.fetch_add(1) == 1) rig.mount->set_alt_az("+40*00#", "000*00#");  // the correction lands
    });
    std::string failure = "did not return";
    std::atomic<bool> done{false};
    std::thread slew([&] {
        failure = thrown_by([&] { rig.driver->slew_to_alt_az(40.0, 0.0); }).second;
        done = true;
    });
    int ended = 0;  // the GOTO whose end the mount has shown
    auto started = rig.clock.now();
    auto last_tick = started;
    const auto give_up = std::chrono::steady_clock::now() + seconds(60);
    while (!done.load() && std::chrono::steady_clock::now() < give_up) {
        if (!rig.clock.wait_for_waiters(1, milliseconds(50))) continue;
        const int running = gotos.load();
        if (running == 0 || (running == 2 && ended == 1 && started < last_tick)) {
            started = rig.clock.now();
            last_tick = started;
        } else if (running > ended && rig.clock.now() - started >= seconds(10)) {
            const auto [ra, dec] = mount_target(rig);
            rig.mount->set_position(ra, dec);
            rig.mount->end_goto();  // the wait's own :GU# is first to see it; no poll tick runs
            ended = running;
            started = rig.clock.now();
        } else if (rig.clock.now() - last_tick >= seconds(29)) {  // a frame no tick refreshes is a lost link
            (void)rig.tick(false);
            last_tick = rig.clock.now();
        }
        rig.clock.advance(milliseconds(250));
        (void)rig.clock.wait_for_woken_settled(seconds(5));
    }
    slew.join();
    rig.mount->set_on_command(nullptr);
    INFO(failure);
    REQUIRE(done.load());
    CHECK(failure.empty());
    CHECK(ended == 2);  // the call returned only after the correction landed
    CHECK(rig.mount->count(":MS#") == 2);
    CHECK(rig.mount->count(":ST0#") == 1);
    // The wait's frame can be a poll old (onstep.instructions.md), so the correction reads Alt/Az itself, after the
    // stop.
    const auto commands = rig.mount->commands();
    const auto st0 = index_of(commands, ":ST0#");
    CHECK(index_of(commands, ":GA#", st0) < index_of(commands, ":MS#", st0));
}

// A link lost on the Alt/Az read before the correction is reported (NotConnected), and no correction :MS# follows. The
// end tick's own Alt/Az read failed (garbled), so the correction reads again, and that read finds the link gone.
// Falsified by: send_alt_az_correction_locked() treating a lost link on its :GA# read as a failed read (it sends the
// correction, a second :MS#).
TEST_CASE("OnStep Alt/Az correction - a lost link on the Alt/Az read before the correction is reported",
          "[onstep][telescope][snapshot][altaz-correction]") {
    Rig rig;
    altaz_rig(rig);
    rig.driver->slew_to_alt_az_async(40.0, 0.0);
    const auto [ra, dec] = mount_target(rig);
    REQUIRE(rig.tick());
    elapse(rig, seconds(30));
    rig.mount->set_position(ra, dec);
    rig.mount->end_goto();
    rig.mount->garble_altaz = true;
    auto& server = rig.server;
    rig.mount->set_on_command([&server](const std::string& c) {
        if (c == ":ST0#") server.hang_up_on(":GA");  // the correction's read, the next :GA# after the stop
    });
    (void)rig.tick();
    rig.mount->set_on_command({});
    CHECK(rig.mount->count(":ST0#") == 1);
    CHECK(thrown_by([&] { (void)rig.driver->get_slewing(); }).first == alpacacore::AlpacaError::NotConnected);
    CHECK(rig.mount->count(":MS#") == 1);
}

// A synchronous SlewToAltAz whose own wait read sees the first GOTO end (no poll tick) sends the correction itself; the
// mount refuses it, and the call throws it, with one correction :MS# only.
// Falsified by: wait_for_slew_complete_locked() not throwing bound_error_ after the correction was refused (the call
// returns normally).
TEST_CASE("OnStep Alt/Az correction - a synchronous SlewToAltAz throws a correction the mount refuses",
          "[onstep][telescope][snapshot][altaz-correction]") {
    Rig rig;
    altaz_rig(rig);
    std::atomic<int> gotos{0};
    rig.mount->set_on_command([&](const std::string& chunk) {
        if (chunk.rfind(":MS", 0) == 0) gotos.fetch_add(1);
    });
    std::pair<int, std::string> failure{-1, "did not throw"};
    std::atomic<bool> done{false};
    std::thread slew([&] {
        failure = thrown_by([&] { rig.driver->slew_to_alt_az(40.0, 0.0); });
        done = true;
    });
    bool ended = false;
    auto started = rig.clock.now();
    auto last_tick = started;
    const auto give_up = std::chrono::steady_clock::now() + seconds(60);
    while (!done.load() && std::chrono::steady_clock::now() < give_up) {
        if (!rig.clock.wait_for_waiters(1, milliseconds(50))) continue;
        if (gotos.load() == 0) {
            started = rig.clock.now();
        } else if (!ended && rig.clock.now() - started >= seconds(30)) {
            const auto [ra, dec] = mount_target(rig);
            {
                std::lock_guard<std::mutex> lock(rig.mount->mutex);
                rig.mount->ms_reply = "1";  // the correction is refused
            }
            rig.mount->set_position(ra, dec);
            rig.mount->end_goto();  // the wait's own :GU# is first to see it; no poll tick runs
            ended = true;
        } else if (!ended && rig.clock.now() - last_tick >= seconds(29)) {  // a frame no tick refreshes is a lost link
            (void)rig.tick(false);
            last_tick = rig.clock.now();
        }
        rig.clock.advance(milliseconds(250));
        (void)rig.clock.wait_for_woken_settled(seconds(5));
    }
    slew.join();
    rig.mount->set_on_command(nullptr);
    REQUIRE(done.load());
    CHECK(failure.first == alpacacore::AlpacaError::DriverException);
    CHECK(contains(failure.second, "Alt/Az GOTO correction refused"));
    CHECK(rig.mount->count(":MS#") == 2);
    CHECK(rig.mount->count(":ST0#") == 1);
}

// A link lost on the correction's :MS# is reported (NotConnected) and the GOTO is not sent again.
// Falsified by: finish_slew_tracking_locked() not sending the correction (no hang-up is met, so Slewing raises no
// NotConnected).
TEST_CASE("OnStep Alt/Az correction - a lost link on the correction is reported, not retried",
          "[onstep][telescope][snapshot][altaz-correction]") {
    Rig rig;
    altaz_rig(rig);
    rig.driver->slew_to_alt_az_async(40.0, 0.0);
    const auto [ra, dec] = mount_target(rig);
    REQUIRE(rig.tick());
    elapse(rig, seconds(30));
    rig.mount->set_position(ra, dec);
    rig.mount->end_goto();
    rig.server.hang_up_on(":MS#");  // the correction's
    (void)rig.tick();
    CHECK(rig.mount->count(":ST0#") == 1);
    CHECK(thrown_by([&] { (void)rig.driver->get_slewing(); }).first == alpacacore::AlpacaError::NotConnected);
    CHECK(rig.mount->count(":MS#") == 1);  // the hung-up :MS# is taken and not logged; none follows it
}

// An RA/Dec slew is never corrected, whatever the firmware did with tracking.
// The slew starts with tracking on, so it owes no :ST0# and therefore no correction.
// Falsified by: send_goto_locked() setting untrack_after_slew_ for a slew that starts with tracking on (a :ST0#).
TEST_CASE("OnStep Alt/Az correction - an RA/Dec slew is never corrected",
          "[onstep][telescope][snapshot][altaz-correction]") {
    Rig rig;
    connect_rates(rig);
    show(rig, "NpEW180#");  // tracking
    rig.mount->follow_goto = true;
    rig.mount->first_goto_tracks = true;
    rig.mount->set_alt_az("+39*49#", "000*09#");
    rig.mount->clear_log();
    rig.driver->slew_to_coordinates_async(2.0, 20.0);
    const auto [ra, dec] = mount_target(rig);
    REQUIRE(rig.tick());
    elapse(rig, seconds(30));
    rig.mount->set_position(ra, dec);
    rig.mount->end_goto();
    REQUIRE(rig.tick());
    elapse(rig, seconds(1));
    CHECK(rig.mount->count(":MS#") == 1);
    CHECK(rig.mount->count(":ST0#") == 0);
    CHECK_NOTHROW(rig.driver->get_slewing());
    CHECK_FALSE(rig.driver->get_slewing());
}

// A limit stop code the first GOTO's status showed is not the correction's: the correction is a new GOTO, so a far
// miss at its end with no code in the end frame names none.
// Falsified by: send_alt_az_correction_locked() not clearing goto_first_stop_code_ when it sets goto_target_ (the
// failure text then names general error 3).
TEST_CASE("OnStep Alt/Az correction - a stop code the first GOTO showed is not named by the correction's failure",
          "[onstep][telescope][snapshot][altaz-correction][limit-stop]") {
    Rig rig;
    altaz_rig(rig);
    rig.driver->slew_to_alt_az_async(40.0, 0.0);
    REQUIRE(rig.tick());   // the first GOTO runs
    show(rig, "pEW183#");  // still running, a limit code showing
    land_first_goto(rig);  // it ends on its RA with no code: :ST0# and the correction go out
    REQUIRE(rig.mount->count(":MS#") == 2);
    elapse(rig, seconds(5));              // the correction runs
    rig.mount->set_position(0.0, -60.0);  // and ends far from its target, no code
    rig.mount->end_goto();
    REQUIRE(rig.tick());
    const auto message = thrown_by([&] { (void)rig.driver->get_slewing(); }).second;
    CHECK(contains(message, "arcsec from its target"));
    CHECK_FALSE(contains(message, "general error"));
}

// A correction whose Alt/Az read failed has no distance to report: the failure text of a refused or silent correction
// says "an unknown distance" in place of the arcsec.
// Falsified by: send_alt_az_correction_locked() building `miss` from the arcsec text when the read failed (the text
// then names "arcsec" and a distance from the unread, zero-filled Alt/Az).
TEST_CASE("OnStep Alt/Az correction - a refused correction after a failed Alt/Az read names an unknown distance",
          "[onstep][telescope][snapshot][altaz-correction]") {
    Rig rig;
    altaz_rig(rig);
    rig.mount->garble_altaz = true;
    rig.driver->slew_to_alt_az_async(40.0, 0.0);
    {
        std::lock_guard<std::mutex> lock(rig.mount->mutex);
        rig.mount->ms_reply = "1";
    }
    land_first_goto(rig);
    CHECK(rig.mount->count(":MS#") == 2);
    const auto [code, message] = thrown_by([&] { (void)rig.driver->get_slewing(); });
    CHECK(code == alpacacore::AlpacaError::DriverException);
    CHECK(contains(message, "Alt/Az GOTO correction refused"));
    CHECK(contains(message, "the mount is an unknown distance from the requested Alt/Az"));
    CHECK_FALSE(contains(message, "arcsec from the requested Alt/Az"));
}

// A plain :MS# (an RA/Dec slew, or the first GOTO of an Alt/Az slew) that gets no reply is stopped (:Q#) and fails for
// the client as the correction's silent :MS# does (above): DriverException "no :MS# reply before the timeout", since a
// timeout is not a refusal. It used to throw InvalidOperation, the mount's "unknown reason" with the empty reply.
// Falsified by: send_goto_locked() throwing the refusal for a plain :MS# again (the `correction` condition back: the
// code is InvalidOperation and the text "the mount refused the GOTO: an unknown reason").
TEST_CASE("OnStep Alt/Az correction - a plain :MS# with no reply is stopped and failed, not refused",
          "[onstep][telescope][snapshot][altaz-correction]") {
    Rig rig;
    altaz_rig(rig);
    {
        std::lock_guard<std::mutex> lock(rig.mount->mutex);
        rig.mount->ms_reply = "";
    }
    const auto [code, message] = thrown_by([&] { rig.driver->slew_to_alt_az_async(40.0, 0.0); });
    CHECK(code == alpacacore::AlpacaError::DriverException);
    CHECK(contains(message, "no :MS# reply before the timeout"));
    CHECK_FALSE(contains(message, "refused"));
    CHECK(rig.mount->count(":Q#") == 1);
    CHECK(rig.mount->count(":MS#") == 1);
}

// The tick that first shows an Alt/Az slew's GOTO ended reads :GA#/:GZ# right after its :GU# (sample_locked()), so the
// correction it sends uses that read and asks the mount nothing more: the second read, a few milliseconds later, only
// repeated it. The synchronous slew keeps its own read (its wait frame can be a poll old; the test above).
// Falsified by: finish_slew_tracking_in_frame_locked() passing no frame Alt/Az (a second :GA#/:GZ# after the :ST0#);
// sample_locked() not setting altaz_read_now (the same).
TEST_CASE("OnStep Alt/Az correction - the poll tick's own Alt/Az read is the correction's, not a second one",
          "[onstep][telescope][snapshot][altaz-correction]") {
    Rig rig;
    altaz_rig(rig);
    rig.driver->slew_to_alt_az_async(40.0, 0.0);
    const auto [ra, dec] = mount_target(rig);
    REQUIRE(rig.tick(false));
    elapse(rig, seconds(30));
    rig.mount->set_position(ra, dec);
    rig.mount->end_goto();
    rig.mount->clear_log();
    REQUIRE(rig.tick(false));  // not a full tick: the end of the motion alone reads Alt/Az
    CHECK(rig.mount->count(":ST0#") == 1);
    CHECK(rig.mount->count(":MS#") == 1);  // the correction
    CHECK(rig.mount->count(":GA#") == 1);
    CHECK(rig.mount->count(":GZ#") == 1);
}

// A home someone else starts right after the GOTO (an 'h' frame, see the home watch tests) ends it: OnStepX refuses a
// GOTO during a home (10.30h Goto.cpp request() ~l.439-443), so the :ST0# and the Alt/Az correction that a first GOTO
// owes are not sent on that frame, and none later (a home with no switches shows 'h' with a GOTO, which sends nothing
// anyway while it runs: the home watch test checks that bound).
// Falsified by: judge_landing_locked() not testing end_goto_for_other_home_locked() (the poll section with no GOTO
// sends :ST0# from the frame's own tracking stop); the synchronous section needs both judge_landing_locked() and
// finish_slew_tracking_from_frame_locked() to stop testing it.
TEST_CASE("OnStep Alt/Az correction - a home someone else started after the GOTO ends it: no :ST0#, no correction",
          "[onstep][telescope][snapshot][altaz-correction]") {
    Rig rig;
    altaz_rig(rig);
    const auto sends_nothing = [&] {
        elapse(rig, seconds(1));
        elapse(rig, seconds(1));
        CHECK(rig.mount->count(":ST0#") == 0);
        CHECK(rig.mount->count(":MS#") == 1);
        CHECK(rig.mount->count(":Q#") == 0);
        CHECK_NOTHROW(rig.driver->get_slewing());
        CHECK(rig.driver->get_slewing());  // Slewing follows the home
    };
    SECTION("poll, a home on switches: 'h' with no GOTO") {
        rig.driver->slew_to_alt_az_async(40.0, 0.0);
        const auto [ra, dec] = mount_target(rig);
        REQUIRE(rig.tick());
        elapse(rig, seconds(30));
        rig.mount->set_position(ra, dec);
        show(rig, "NphgEW180#");  // the GOTO ended on its RA, tracking; a hand controller's home runs
        rig.clock.advance(seconds(3));
        sends_nothing();
    }
    SECTION("synchronous, a home on switches") {
        std::atomic<int> stage{-1};
        rig.mount->set_on_command([&](const std::string& chunk) {
            if (chunk.rfind(":MS", 0) == 0) {
                stage = 0;
            } else if (chunk.rfind(":GU", 0) == 0 && stage.load() == 0) {
                stage = 1;  // the GOTO the fake shows runs
            } else if (chunk.rfind(":GU", 0) == 0 && stage.load() == 1) {
                const auto [ra, dec] = mount_target(rig);
                rig.mount->set_position(ra, dec);
                rig.mount->set_status("NphgEW180#");
                stage = 2;
            }
        });
        CHECK_NOTHROW(synchronous_slew_alt_az(rig));
        rig.mount->set_on_command(nullptr);
        CHECK(rig.mount->count(":ST0#") == 0);
        CHECK(rig.mount->count(":MS#") == 1);
        CHECK(rig.mount->count(":Q#") == 0);
        CHECK(rig.driver->get_slewing());
    }
}
