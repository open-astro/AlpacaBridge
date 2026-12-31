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

// OnStep GOTO bound, landing check and tracking stop (issues #2406, #3755, #3756, #3806).

#include <alpacacore/telescope_driver.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/vendor/onstep/onstep_telescope_driver.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <mutex>
#include <numbers>
#include <string>
#include <thread>
#include <utility>

#include "catch2_compat.h"
#include "driver_rig.h"
#include "onstep_log_probes.h"
#include "onstep_telescope_rig.h"

namespace onstep = alpacacore::vendor::onstep;

namespace {

using alpacacore::test::error_code_of;
using alpacacore::test::thrown_by;
using alpacacore::test::worker_code_of;
using alpacacore::test::onstep_telescope::base_rate;
using alpacacore::test::onstep_telescope::connect_paused;
using alpacacore::test::onstep_telescope::connect_rates;
using alpacacore::test::onstep_telescope::contains;
using alpacacore::test::onstep_telescope::elapse;
using alpacacore::test::onstep_telescope::goto_started;
using alpacacore::test::onstep_telescope::kGotoStatus;
using alpacacore::test::onstep_telescope::LevelCounter;
using alpacacore::test::onstep_telescope::lose_and_relink;
using alpacacore::test::onstep_telescope::Rig;
using alpacacore::test::onstep_telescope::show;
using alpacacore::test::onstep_telescope::synchronous_call;
using std::chrono::milliseconds;
using std::chrono::seconds;

}  // namespace

// #3755: a slow mount's meridian flip can take longer than 120 s (OnStepX's default base slew rate is 1 deg/s, so a
// 180-degree flip takes 3 minutes). The GOTO bound is 1080 s divided by the base slew rate read at connect (:GX93#
// us/step, :GXE4# steps per degree), never under 120 s and never over 20 minutes; the failure text names the bound
// the GOTO took. A rate that does not read keeps 120 s: the default mount answers "0#" to both, as in the
// goto-safety tests of test_onstep_telescope.cpp.
// Falsified by: the :MS# deadline or the stop text back at a fixed 120 s (the first two sections), the synchronous
// wait back at 120 s (the third), seed_motion_bounds_locked() dropping the GOTO floor (the fourth) or its 20-minute
// cap (the fifth), or reset_session_state_locked() leaving the scaled bound after a relink to a mount whose rate no
// longer reads (the last).
TEST_CASE("OnStep goto-safety - the GOTO bound follows a slow mount's base slew rate, never under 120 s",
          "[onstep][telescope][snapshot][goto-safety]") {
    Rig rig;
    SECTION("a 1 deg/s base: a 3-minute flip lands") {
        base_rate(rig, "250.000", "4000");
        goto_started(rig);
        show(rig, kGotoStatus);
        elapse(rig, seconds(180) - seconds(3));
        CHECK_NOTHROW(rig.driver->get_slewing());
        CHECK(rig.mount->count(":Q#") == 0);
        rig.mount->set_position(2.0, 20.0);
        show(rig, "NpEW180#");
        CHECK_FALSE(rig.driver->get_slewing());
        CHECK(rig.mount->count(":Q#") == 0);
    }
    SECTION("a 1 deg/s base: a GOTO still running at 1080 s is stopped") {
        base_rate(rig, "250.000", "4000");
        goto_started(rig);
        show(rig, kGotoStatus);
        for (int i = 0; i < 35; ++i) {  // fresh frames: a frame no tick refreshes for 30 s is a lost link (#2495)
            elapse(rig, seconds(30));
        }
        elapse(rig, seconds(1080) - seconds(3) - seconds(35 * 30) - milliseconds(1));
        CHECK(rig.mount->count(":Q#") == 0);
        elapse(rig, milliseconds(1));
        CHECK(rig.mount->count(":Q#") >= 1);
        CHECK(contains(thrown_by([&] { (void)rig.driver->get_slewing(); }).second,
                       "The GOTO did not end within 1080 s; the driver stopped it"));
    }
    SECTION("a 2 deg/s base: the synchronous wait takes the same bound") {
        base_rate(rig, "125.000", "4000");  // 2 deg/s: 540 s
        connect_rates(rig);
        show(rig, "NpEW180#");
        auto* mount = rig.mount.get();
        rig.mount->set_on_command([mount](const std::string& c) {
            if (c.rfind(":MS", 0) == 0) mount->set_status(kGotoStatus);  // the GOTO starts and never ends
        });
        const auto started = rig.clock.now();
        std::string failure;
        std::atomic<bool> done{false};
        std::thread slew([&] {
            failure = thrown_by([&] { rig.driver->slew_to_coordinates(2.0, 20.0); }).second;
            done = true;
        });
        // The wait's 250 ms sleeps, with a poll tick each 29 s: a frame no tick refreshes for 30 s is a lost link
        // (#2495).
        auto last_tick = rig.clock.now();
        const auto give_up = std::chrono::steady_clock::now() + seconds(60);
        while (!done.load() && std::chrono::steady_clock::now() < give_up) {
            if (!rig.clock.wait_for_waiters(1, milliseconds(50))) continue;
            if (rig.clock.now() - last_tick >= seconds(29)) {
                (void)rig.tick(false);
                last_tick = rig.clock.now();
            }
            rig.clock.advance(milliseconds(250));
            (void)rig.clock.wait_for_woken_settled(seconds(5));
        }
        slew.join();
        INFO(failure);
        rig.mount->set_on_command({});
        CHECK(rig.clock.now() - started > seconds(540));
        CHECK(rig.clock.now() - started < seconds(542));
        CHECK(contains(failure, "The GOTO did not end within 540 s; the driver stopped it"));
        CHECK(rig.mount->count(":Q#") >= 1);
    }
    SECTION("a fast mount keeps the floor") {
        base_rate(rig, "25.000", "4000");  // 10 deg/s: 108 s, under the floor
        goto_started(rig);
        show(rig, kGotoStatus);
        for (int i = 0; i < 3; ++i) {
            elapse(rig, seconds(29));
        }
        elapse(rig, seconds(120) - seconds(3) - seconds(87) - milliseconds(1));
        CHECK(rig.mount->count(":Q#") == 0);
        elapse(rig, milliseconds(1));
        CHECK(contains(thrown_by([&] { (void)rig.driver->get_slewing(); }).second,
                       "The GOTO did not end within 120 s; the driver stopped it"));
    }
    SECTION("a very slow mount is capped at 20 minutes") {
        base_rate(rig, "1000.000", "4000");  // 0.25 deg/s: 4320 s of travel
        goto_started(rig);
        show(rig, kGotoStatus);
        for (int i = 0; i < 39; ++i) {  // fresh frames inside the 30 s staleness bound (#2495)
            elapse(rig, seconds(30));
        }
        elapse(rig, seconds(1200) - seconds(3) - seconds(39 * 30) - milliseconds(1));
        CHECK(rig.mount->count(":Q#") == 0);
        elapse(rig, milliseconds(1));
        CHECK(contains(thrown_by([&] { (void)rig.driver->get_slewing(); }).second,
                       "The GOTO did not end within 1200 s; the driver stopped it"));
    }
    SECTION("a relink to a mount whose rate no longer reads goes back to 120 s") {
        base_rate(rig, "250.000", "4000");
        connect_rates(rig);
        base_rate(rig, "", "");
        lose_and_relink(rig);
        show(rig, "NpEW180#");
        rig.driver->slew_to_coordinates_async(2.0, 20.0);
        show(rig, kGotoStatus);
        for (int i = 0; i < 4; ++i) {
            elapse(rig, seconds(29));
        }
        elapse(rig, seconds(4));  // 120 s
        CHECK(contains(thrown_by([&] { (void)rig.driver->get_slewing(); }).second,
                       "The GOTO did not end within 120 s; the driver stopped it"));
    }
}

namespace {

// The RA (hours) and Dec (degrees) of the last :Sr and :Sd the mount received.
std::pair<double, double> sent_target(const Rig& rig) {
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
    return {ra, dec};
}

}  // namespace

// #3756: a GOTO sent with Tracking off (an Alt/Az slew) holds its target's hour angle, so the RA the mount reports at
// the end has moved on by the sidereal time since the :MS#. The landing is judged against the target RA advanced by
// that time, so a slow Alt/Az slew that landed is not stopped (on stable/7.0 a 49 s slew on a DIY OnStepX controller
// was stopped as a 718 arcsec miss), an untracked GOTO that really ended far away still is, and a tracked GOTO is
// judged against its fixed RA as before. OnStepX turns tracking on for the first GOTO after a boot or a home reset
// (Goto.cpp, firstGoto), so an Alt/Az slew whose end frame shows tracking held its RA: both the landing judgment and
// the #2296 watch, which judges a stop code's landing, keep the RA then.
// Falsified by: judge_landing_locked() not advancing the target RA (the first section), or advancing it for every
// GOTO (the third), or for an end frame that shows tracking (the fourth); watched_goto_landed_locked() advancing it
// for an end status that shows tracking (the fourth: its stop code then fails the slew).
TEST_CASE("OnStep goto-safety - an untracked GOTO's landing is judged in hour angle",
          "[onstep][telescope][snapshot][goto-safety]") {
    Rig rig;
    constexpr double kSiderealHoursPerSecond = 1.00273790935 / 3600.0;
    constexpr int kSlewSeconds = 90;
    // The GOTO runs `slew_seconds`, with a tick each 30 s (a frame no tick refreshes for 30 s is a lost link, #2495),
    // and ends at `ra_offset_hours` past the target RA it was sent.
    const auto run_and_end = [&](const char* running, const char* ended, double ra_offset_hours, int slew_seconds) {
        const auto [ra, dec] = sent_target(rig);
        REQUIRE(ra != 0.0);
        show(rig, running);
        for (int i = 0; i < slew_seconds / 30; ++i) {
            elapse(rig, seconds(30));
        }
        rig.mount->set_position(ra + ra_offset_hours, dec);
        show(rig, ended);
    };
    SECTION("an Alt/Az slew that lands after 90 s is not stopped") {
        connect_rates(rig);
        show(rig, "nNpEW180#");  // Tracking off
        rig.mount->clear_log();
        rig.driver->slew_to_alt_az_async(40.0, 0.0);
        run_and_end("npEW180#", "nNpEW180#", kSlewSeconds * kSiderealHoursPerSecond, kSlewSeconds);
        CHECK_NOTHROW(rig.driver->get_slewing());
        CHECK_FALSE(rig.driver->get_slewing());
        CHECK(rig.mount->count(":Q#") == 0);
    }
    SECTION("an Alt/Az slew that ends far from its hour angle is stopped") {
        connect_rates(rig);
        show(rig, "nNpEW180#");
        rig.mount->clear_log();
        rig.driver->slew_to_alt_az_async(40.0, 0.0);
        // 0.1 h (1.5 degrees) short of the hour angle it holds
        run_and_end("npEW180#", "nNpEW180#", kSlewSeconds * kSiderealHoursPerSecond + 0.1, kSlewSeconds);
        CHECK(contains(thrown_by([&] { (void)rig.driver->get_slewing(); }).second, "arcsec from its target"));
        CHECK(rig.mount->count(":Q#") >= 1);
    }
    SECTION("a landing is judged by its distance on the sky, also near the pole (#4147)") {
        const double dec = GENERATE(45.0, 89.0);
        const double miss_arcsec = GENERATE(60.0, 700.0);
        CAPTURE(dec, miss_arcsec);
        connect_rates(rig);
        show(rig, "NpEW180#");  // tracking
        rig.mount->clear_log();
        rig.driver->slew_to_coordinates_async(2.0, dec);
        const double offset_hours = miss_arcsec / 3600.0 / 15.0 / std::cos(dec * std::numbers::pi / 180.0);
        run_and_end("pEW180#", "NpEW180#", offset_hours, 30);
        if (miss_arcsec > 600.0) {
            CHECK(contains(thrown_by([&] { (void)rig.driver->get_slewing(); }).second, "arcsec from its target"));
            CHECK(rig.mount->count(":Q#") >= 1);
        } else {
            CHECK_NOTHROW(rig.driver->get_slewing());
            CHECK_FALSE(rig.driver->get_slewing());
            CHECK(rig.mount->count(":Q#") == 0);
        }
    }
    SECTION("a tracked GOTO is judged against its RA") {
        connect_rates(rig);
        show(rig, "NpEW180#");  // tracking
        rig.mount->clear_log();
        rig.driver->slew_to_coordinates_async(2.0, 20.0);
        // Where an untracked GOTO would have landed: 1350 arcsec off the RA a tracked GOTO holds.
        run_and_end("pEW180#", "NpEW180#", kSlewSeconds * kSiderealHoursPerSecond, kSlewSeconds);
        CHECK(contains(thrown_by([&] { (void)rig.driver->get_slewing(); }).second, "arcsec from its target"));
    }
    SECTION("an Alt/Az slew the firmware tracks (OnStepX's first GOTO) lands on its RA") {
        base_rate(rig, "1000.000", "4000");  // 0.25 deg/s: a 6-minute GOTO is inside its bound (#3755)
        connect_rates(rig);
        show(rig, "nNpEW180#");  // Tracking off
        rig.mount->clear_log();
        rig.driver->slew_to_alt_az_async(40.0, 0.0);
        // OnStepX turned tracking on with the GOTO; it ends on the RA it was sent, with a stop code (a limit the
        // tracking then crossed), which the #2296 watch judges by where the mount ended. 6 minutes: the end is on the
        // RA it was sent (0 arcsec, inside the 600 arcsec the far-miss judge allows), and the RA an untracked GOTO
        // would hold moves 1.5 degrees in that time (about 1.44 degrees, 5200 arcsec, on the sky at the target's
        // declination of 16 degrees).
        run_and_end("pEW180#", "NpEW187#", 0.0, 360);
        CHECK_NOTHROW(rig.driver->get_slewing());
        CHECK(rig.mount->count(":Q#") == 0);
    }
    // Falsified by: onstep_telescope_driver.cpp:4573 start_slew_locked() setting `goto_fixed_hour_angle_ = true`
    // whatever the watch says (the tracked GOTO is judged in hour angle: a 1350 arcsec far miss)
    SECTION("a tracked GOTO whose end frame shows tracking off is judged against its RA") {
        connect_rates(rig);
        show(rig, "NpEW180#");  // tracking
        rig.mount->clear_log();
        rig.driver->slew_to_coordinates_async(2.0, 20.0);
        run_and_end("npEW180#", "nNpEW180#", 0.0, kSlewSeconds);  // the mount stopped tracking during the GOTO
        CHECK_NOTHROW(rig.driver->get_slewing());
        CHECK(rig.mount->count(":Q#") == 0);
    }
    // The sidereal rate, not its inverse: over 6 minutes the two differ by 30 arcsec, so an end 585 arcsec past the
    // hour angle it held lands, inside the 600 arcsec far-miss bound.
    // Falsified by: onstep_telescope_driver.cpp:483 fixed_hour_angle_ra_drift_hours() dividing by kSiderealPerSolar
    // (the target lags 615 arcsec and the GOTO is stopped as a far miss)
    SECTION("an Alt/Az slew's hour angle moves at the sidereal rate") {
        base_rate(rig, "1000.000", "4000");  // 0.25 deg/s: a 6-minute GOTO is inside its bound (#3755)
        connect_rates(rig);
        show(rig, "nNpEW180#");
        rig.mount->clear_log();
        rig.driver->slew_to_alt_az_async(40.0, 0.0);
        run_and_end("npEW180#", "nNpEW180#", 360 * kSiderealHoursPerSecond + 585.0 / 54000.0, 360);
        CHECK_NOTHROW(rig.driver->get_slewing());
        CHECK(rig.mount->count(":Q#") == 0);
    }
}

// OnStepX turns tracking on for the first GOTO after a boot or a home reset (Goto.cpp, firstGoto), but an Alt/Az slew
// is sent with Tracking off (ITelescopeV4), so the mount would track away from the Alt/Az it was sent to. A slew that
// started untracked and ended tracked gets :ST0#, once; one that ended untracked gets none; a client Tracking write
// during it that changes the tracking owns the state and leaves its landing unjudged, and one that changes nothing
// keeps the far-miss check; the :ST0# is owed after a stop code and after a far miss too; and a tracked equatorial
// slew keeps the #1230 restore.
// Falsified by: dispatch_goto_locked() not setting untrack_after_slew_ (a, e, f: no :ST0#);
// finish_slew_tracking_locked() sending :ST0# without the end frame showing tracking (b), or without clearing the flag
// (a: a second :ST0# on the next tick), or writing tracking off through after the mount refused the :ST0# (g);
// set_tracking() not clearing untrack_after_slew_ (c: a :ST0# after the client's write) or not resetting goto_target_
// (c: a far miss :Q#) or not clearing goto_seen_slewing_ (c: SiteLatitude refused after the GOTO);
// finish_slew_tracking_locked() sending :ST0# for a tracked slew, or not sending :Te# (d); the synchronous wait not
// calling finish_slew_tracking_from_frame_locked() (e); abort_slew()'s restore block not running for
// untrack_after_slew_ (f); set_tracking() resetting goto_target_ for a write that changes nothing (h: no far miss,
// i: no far miss); note_motion_end_locked() clearing untrack_after_slew_ for a stop code (j: no :ST0#);
// stop_goto_locked() clearing untrack_after_slew_ (k: no :ST0# after the far miss; l: none on the next tick).
// set_tracking() reading whether the write changes the tracking before the exchange instead of after it (m: the frame a
// poll published during the exchange is missed, and the far miss is not judged).
TEST_CASE("OnStep goto-safety - an untracked GOTO the firmware tracked is stopped",
          "[onstep][telescope][snapshot][goto-safety]") {
    Rig rig;
    connect_rates(rig);
    show(rig, "nNpEW180#");  // Tracking off
    rig.mount->clear_log();
    SECTION("an Alt/Az slew whose end frame shows tracking gets :ST0# once") {
        rig.driver->slew_to_alt_az_async(40.0, 0.0);
        const auto [ra, dec] = sent_target(rig);
        show(rig, "pEW180#");  // OnStepX turned tracking on with the GOTO
        elapse(rig, seconds(3));
        rig.mount->set_position(ra, dec);
        show(rig, "NpEW180#");  // ended on its RA, tracking
        CHECK(rig.mount->count(":ST0#") == 1);
        CHECK_FALSE(rig.driver->get_tracking());
        CHECK(rig.mount->count(":Q#") == 0);
        elapse(rig, seconds(1));  // the fake keeps showing tracking, as a mount that ignored the stop would
        CHECK(rig.mount->count(":ST0#") == 1);  // once
    }
    SECTION("an Alt/Az slew whose end frame shows tracking off gets none") {
        rig.driver->slew_to_alt_az_async(40.0, 0.0);
        const auto [ra, dec] = sent_target(rig);
        show(rig, "npEW180#");
        elapse(rig, seconds(3));
        rig.mount->set_position(ra, dec);
        show(rig, "nNpEW180#");
        elapse(rig, seconds(1));
        CHECK(rig.mount->count(":ST0#") == 0);
        CHECK_FALSE(rig.driver->get_tracking());
    }
    SECTION("a Tracking write during the GOTO: no :ST0# at its end, and a far end is not a far miss") {
        rig.driver->slew_to_alt_az_async(40.0, 0.0);
        const auto [ra, dec] = sent_target(rig);
        show(rig, "npEW180#");
        rig.driver->set_tracking(true);
        rig.mount->clear_log();
        elapse(rig, seconds(3));
        rig.mount->set_position(ra + 0.5, dec);  // 7.5 degrees from the target: a far miss otherwise
        show(rig, "NpEW180#");
        elapse(rig, seconds(1));
        CHECK(rig.mount->count(":ST0#") == 0);
        CHECK(rig.mount->count(":Q#") == 0);
        CHECK_NOTHROW(rig.driver->get_slewing());
        CHECK(rig.driver->get_tracking());
        CHECK_NOTHROW(rig.driver->set_site_latitude(12.5));  // the landed GOTO no longer counts as running
    }
    SECTION("a tracked equatorial slew that ends untracked gets the #1230 restore, not :ST0#") {
        show(rig, "NpEW180#");  // tracking
        rig.driver->slew_to_coordinates_async(12.0, 45.0);
        show(rig, "pEW180#");
        elapse(rig, seconds(3));
        show(rig, "nNpEW180#");  // ended with tracking off
        CHECK(rig.mount->count(":Te#") == 1);
        CHECK(rig.mount->count(":ST0#") == 0);
        CHECK(rig.driver->get_tracking());
    }
    SECTION("a synchronous SlewToAltAz returns with :ST0# sent when the end frame showed tracking") {
        std::atomic<int> reads_after_goto{-1};        // -1: the :MS# has not gone out
        rig.mount->set_alt_az("+40*00#", "000*00#");  // on the request: no Alt/Az correction follows the :ST0#
        rig.mount->set_on_command([&](const std::string& chunk) {
            if (chunk.rfind(":MS", 0) == 0) {
                reads_after_goto = 0;
                double ra = 0.0;
                double dec = 0.0;
                {
                    std::lock_guard<std::mutex> lock(rig.mount->mutex);
                    ra = rig.mount->target_ra;
                    dec = rig.mount->target_dec;
                }
                rig.mount->set_position(ra, dec);  // lands on the target, tracking
            } else if (chunk.rfind(":GU", 0) == 0 && reads_after_goto.load() >= 0) {
                rig.mount->set_status(reads_after_goto.fetch_add(1) == 0 ? "pEW180#" : "NpEW180#");
            }
        });
        REQUIRE_NOTHROW(synchronous_call(rig, [&] { rig.driver->slew_to_alt_az(40.0, 0.0); }));
        rig.mount->set_on_command(nullptr);
        CHECK(rig.mount->count(":ST0#") == 1);
        CHECK_FALSE(rig.driver->get_tracking());
        CHECK_FALSE(rig.driver->get_slewing());
    }
    SECTION("AbortSlew of an untracked GOTO the firmware tracked sends :ST0#") {
        rig.driver->slew_to_alt_az_async(40.0, 0.0);
        show(rig, "pEW180#");  // tracking came on with the GOTO
        rig.driver->abort_slew();
        CHECK(rig.mount->count(":ST0#") == 1);
        CHECK_FALSE(rig.driver->get_tracking());
    }
    SECTION("an Alt/Az slew whose :ST0# the mount refuses keeps reading tracking, and is not resent") {
        rig.mount->refuse(":ST0#", "22#");  // any code: the driver does not read it here
        rig.driver->slew_to_alt_az_async(40.0, 0.0);
        const auto [ra, dec] = sent_target(rig);
        show(rig, "pEW180#");
        elapse(rig, seconds(3));
        rig.mount->set_position(ra, dec);
        show(rig, "NpEW180#");  // ended on its RA, tracking; the :ST0# then answers 0
        CHECK(rig.mount->count(":ST0#") == 1);
        CHECK(rig.driver->get_tracking());  // a refused stop writes nothing through: the frame's tracking stands
        CHECK(rig.mount->count(":Q#") == 0);
        elapse(rig, seconds(1));
        CHECK(rig.mount->count(":ST0#") == 1);  // given up, not retried
        CHECK(rig.driver->get_tracking());
    }
    SECTION("a tracked equatorial GOTO whose Tracking write changes nothing keeps its far-miss check") {
        show(rig, "NpEW180#");  // tracking
        rig.driver->slew_to_coordinates_async(12.0, 45.0);
        const auto [ra, dec] = sent_target(rig);
        show(rig, "pEW180#");
        rig.mount->clear_log();
        rig.driver->set_tracking(true);  // already tracking: nothing changes
        elapse(rig, seconds(3));
        rig.mount->set_position(ra + 0.5, dec);  // 7.5 degrees from the target
        show(rig, "NpEW180#");
        CHECK(rig.mount->count(":Q#") >= 1);
        CHECK(contains(thrown_by([&] { (void)rig.driver->get_slewing(); }).second, "arcsec from its target"));
    }
    SECTION("an Alt/Az GOTO the firmware tracked whose Tracking write changes nothing: far miss, no :ST0#") {
        rig.driver->slew_to_alt_az_async(40.0, 0.0);
        const auto [ra, dec] = sent_target(rig);
        show(rig, "pEW180#");  // OnStepX turned tracking on with the GOTO
        rig.mount->clear_log();
        rig.driver->set_tracking(true);  // the frame shows tracking: nothing changes, and the client owns the state
        elapse(rig, seconds(3));
        rig.mount->set_position(ra + 0.5, dec);
        show(rig, "NpEW180#");
        elapse(rig, seconds(1));
        CHECK(rig.mount->count(":Q#") >= 1);
        CHECK(contains(thrown_by([&] { (void)rig.driver->get_slewing(); }).second, "arcsec from its target"));
        CHECK(rig.mount->count(":ST0#") == 0);
        CHECK(rig.driver->get_tracking());
    }
    SECTION("a poll frame published during the Tracking exchange decides whether the write changes anything") {
        rig.driver->slew_to_alt_az_async(40.0, 0.0);
        const auto [ra, dec] = sent_target(rig);
        show(rig, "npEW180#");             // running, tracking off
        rig.mount->set_status("pEW180#");  // OnStepX turned tracking on with the GOTO
        std::atomic<bool> sampled{false};
        std::atomic<bool> published{false};
        std::atomic<bool> release{false};
        onstep::seams_for_testing(*rig.driver).status_poll_after_sample.set([&] {
            sampled = true;
            for (int i = 0; i < 500 && !release.load(); ++i) std::this_thread::sleep_for(milliseconds(10));
        });
        // The tick sampled tracking on and holds its publish until the :Te# exchange is under way.
        std::thread tick([&] {
            REQUIRE(rig.tick());
            published = true;
        });
        for (int i = 0; i < 500 && !sampled.load(); ++i) std::this_thread::sleep_for(milliseconds(10));
        REQUIRE(sampled.load());
        rig.mount->set_on_command([&](const std::string& chunk) {
            if (chunk.rfind(":Te", 0) != 0) return;
            release = true;  // the tick publishes its frame (tracking on) while mutex_ is dropped for this exchange
            for (int i = 0; i < 500 && !published.load(); ++i) std::this_thread::sleep_for(milliseconds(10));
        });
        rig.driver->set_tracking(true);  // the frame says on by now: this write changes nothing
        tick.join();
        rig.mount->set_on_command(nullptr);
        onstep::seams_for_testing(*rig.driver).status_poll_after_sample.set(nullptr);
        REQUIRE(published.load());
        rig.mount->clear_log();
        elapse(rig, seconds(3));
        rig.mount->set_position(ra + 0.5, dec);  // 7.5 degrees from the target
        show(rig, "NpEW180#");
        CHECK(rig.mount->count(":Q#") >= 1);
        CHECK(contains(thrown_by([&] { (void)rig.driver->get_slewing(); }).second, "arcsec from its target"));
    }
    SECTION("an Alt/Az GOTO the firmware tracked that ends with a stop code gets :ST0# once") {
        rig.driver->slew_to_alt_az_async(40.0, 0.0);
        const auto [ra, dec] = sent_target(rig);
        show(rig, "pEW180#");
        elapse(rig, seconds(3));
        rig.mount->set_position(ra, dec);
        show(rig, "NpEW187#");  // on its target, with a stop code (the meridian limit), tracking
        CHECK(rig.mount->count(":ST0#") == 1);
        CHECK_FALSE(rig.driver->get_tracking());
        elapse(rig, seconds(1));
        CHECK(rig.mount->count(":ST0#") == 1);
    }
    SECTION("an Alt/Az GOTO the firmware tracked that ends far off gets :Q# and :ST0# once") {
        rig.driver->slew_to_alt_az_async(40.0, 0.0);
        const auto [ra, dec] = sent_target(rig);
        show(rig, "pEW180#");
        elapse(rig, seconds(3));
        rig.mount->set_position(ra + 0.5, dec);  // 7.5 degrees from the target
        show(rig, "NpEW180#");
        CHECK(rig.mount->count(":Q#") >= 1);
        CHECK(rig.mount->count(":ST0#") == 1);
        CHECK(contains(thrown_by([&] { (void)rig.driver->get_slewing(); }).second, "arcsec from its target"));
        elapse(rig, seconds(1));
        CHECK(rig.mount->count(":ST0#") == 1);
    }
    SECTION("a synchronous SlewToAltAz that throws a far miss still gets :ST0# once, on the next tick") {
        std::atomic<int> reads_after_goto{-1};  // -1: the :MS# has not gone out
        rig.mount->set_on_command([&](const std::string& chunk) {
            if (chunk.rfind(":MS", 0) == 0) {
                reads_after_goto = 0;
                double ra = 0.0;
                double dec = 0.0;
                {
                    std::lock_guard<std::mutex> lock(rig.mount->mutex);
                    ra = rig.mount->target_ra;
                    dec = rig.mount->target_dec;
                }
                rig.mount->set_position(ra + 0.5, dec);  // 7.5 degrees from the target
            } else if (chunk.rfind(":GU", 0) == 0 && reads_after_goto.load() >= 0) {
                rig.mount->set_status(reads_after_goto.fetch_add(1) == 0 ? "pEW180#" : "NpEW180#");
            }
        });
        const auto [code, message] =
            thrown_by([&] { synchronous_call(rig, [&] { rig.driver->slew_to_alt_az(40.0, 0.0); }); });
        rig.mount->set_on_command(nullptr);
        CHECK(code == alpacacore::AlpacaError::DriverException);
        CHECK(contains(message, "arcsec from its target"));
        CHECK(rig.mount->count(":Q#") >= 1);
        elapse(rig, seconds(1));
        CHECK(rig.mount->count(":ST0#") == 1);
        CHECK_FALSE(rig.driver->get_tracking());
        elapse(rig, seconds(1));
        CHECK(rig.mount->count(":ST0#") == 1);
    }
}

// #3806: the client that sent the GOTO must see a tracking stop the mount refused, since the mount then tracks away
// from the Alt/Az it was sent to. Slewing (or the synchronous slew) raises it, after a landing, an AbortSlew or a limit
// stop, until the next motion command or a connect; a client can repeat it, so its log line is INFO (decision 0007
// rule 9).
TEST_CASE("OnStep goto-safety - a refused tracking stop after a GOTO is raised to the client and logged at INFO",
          "[onstep][telescope][snapshot][goto-safety]") {
    using alpacacore::logging::LogLevel;
    constexpr const char* kRefused = "Tracking stop after the GOTO (the firmware turned tracking on) was refused";
    Rig rig;
    connect_rates(rig);
    show(rig, "nNpEW180#");  // Tracking off
    rig.mount->clear_log();
    rig.mount->refuse(":ST0#", "22#");  // any code: the driver does not read it here
    const alpacacore::test::CaseLog log("OnStep");
    const auto slewing = [&] { return thrown_by([&] { (void)rig.driver->get_slewing(); }); };
    // An Alt/Az slew that lands with tracking on.
    const auto land = [&] {
        rig.driver->slew_to_alt_az_async(40.0, 0.0);
        const auto [ra, dec] = sent_target(rig);
        show(rig, "pEW180#");
        elapse(rig, seconds(3));
        rig.mount->set_position(ra, dec);
        show(rig, "NpEW180#");
    };
    SECTION("an asynchronous slew: Slewing raises it until the next motion command") {
        land();
        const auto [code, message] = slewing();
        CHECK(code == alpacacore::AlpacaError::DriverException);
        CHECK(contains(message, kRefused));
        elapse(rig, seconds(1));
        CHECK(slewing().first == alpacacore::AlpacaError::DriverException);  // kept
        rig.driver->abort_slew();
        CHECK(slewing().first == 0);
    }
    SECTION("a reconnect clears it") {
        land();
        REQUIRE(slewing().first == alpacacore::AlpacaError::DriverException);
        rig.driver->set_connected(false);
        connect_paused(rig);
        CHECK(slewing().first == 0);
    }
    SECTION("a synchronous slew throws it") {
        std::atomic<int> reads_after_goto{-1};  // -1: the :MS# has not gone out
        rig.mount->set_on_command([&](const std::string& chunk) {
            if (chunk.rfind(":MS", 0) == 0) {
                reads_after_goto = 0;
                double ra = 0.0;
                double dec = 0.0;
                {
                    std::lock_guard<std::mutex> lock(rig.mount->mutex);
                    ra = rig.mount->target_ra;
                    dec = rig.mount->target_dec;
                }
                rig.mount->set_position(ra, dec);
            } else if (chunk.rfind(":GU", 0) == 0 && reads_after_goto.load() >= 0) {
                rig.mount->set_status(reads_after_goto.fetch_add(1) == 0 ? "pEW180#" : "NpEW180#");
            }
        });
        const auto [code, message] =
            thrown_by([&] { synchronous_call(rig, [&] { rig.driver->slew_to_alt_az(40.0, 0.0); }); });
        rig.mount->set_on_command(nullptr);
        CHECK(code == alpacacore::AlpacaError::DriverException);
        CHECK(contains(message, kRefused));
    }
    SECTION("AbortSlew stops the mount, and Slewing then raises it") {
        rig.driver->slew_to_alt_az_async(40.0, 0.0);
        show(rig, "pEW180#");
        CHECK_NOTHROW(rig.driver->abort_slew());
        const auto [code, message] = slewing();
        CHECK(code == alpacacore::AlpacaError::DriverException);
        CHECK(contains(message, kRefused));
    }
    SECTION("a GOTO the mount stopped at a limit: Slewing names both") {
        rig.driver->slew_to_alt_az_async(40.0, 0.0);
        show(rig, "pEW180#");
        elapse(rig, seconds(3));
        show(rig, "NpEW182#");  // the horizon limit, far from the target, still tracking
        const auto [code, message] = slewing();
        CHECK(code == alpacacore::AlpacaError::DriverException);
        CHECK(contains(message, "horizon limit"));
        CHECK(contains(message, kRefused));
    }
    SECTION("a GOTO that ended far from its target: Slewing names both") {
        rig.driver->slew_to_alt_az_async(40.0, 0.0);
        const auto [ra, dec] = sent_target(rig);
        show(rig, "pEW180#");
        elapse(rig, seconds(3));
        rig.mount->set_position(ra + 0.5, dec);
        show(rig, "NpEW180#");
        const std::string message = slewing().second;
        CHECK(contains(message, "arcsec from its target"));
        CHECK(contains(message, kRefused));
    }
    CHECK(rig.mount->count(":ST0#") == 1);
    CHECK(log.count(kRefused, LogLevel::Info) >= 1);
    CHECK(log.count(kRefused, LogLevel::Warn) == 0);
    CHECK(log.count(kRefused, LogLevel::Error) == 0);
}

// #2406: every stop the driver sends on its own is tried even when the link drops under it, and each failure is
// logged at ERROR with what it was: after an unanswered :MS#, at the 120 s GOTO bound and in the relink after a link
// loss (the stop check's re-send: "an AbortSlew re-send that fails is logged at ERROR").
TEST_CASE("OnStep goto-safety - a stop the driver sends that fails is logged at ERROR",
          "[onstep][telescope][snapshot][goto-safety]") {
    Rig rig;
    SECTION("after an unanswered :MS#") {
        connect_rates(rig);
        show(rig, "NpEW180#");
        auto* mount = rig.mount.get();
        rig.mount->set_on_command([mount](const std::string& c) { mount->mute = c == ":MS#"; });
        rig.server.hang_up_on(":Q#");
        LevelCounter logged("stop after an unanswered :MS# failed");
        CHECK(error_code_of([&] { rig.driver->slew_to_coordinates_async(2.0, 20.0); }) != 0);
        CHECK(logged.error() == 1);
        rig.mount->set_on_command({});
    }
    SECTION("at the GOTO bound") {
        goto_started(rig);
        show(rig, kGotoStatus);  // the mount runs the GOTO
        rig.server.hang_up_on(":Q#");
        LevelCounter logged("Stop of a GOTO failed");
        rig.clock.advance(seconds(120));
        (void)rig.tick();
        CHECK(logged.error() >= 1);
    }
    SECTION("in the relink after a link loss") {
        connect_paused(rig);
        REQUIRE(rig.server.drop_connections());
        REQUIRE(alpacacore::test::wait_until([&] { return !rig.driver->get_connected(); }));
        rig.server.hang_up_on(":Q#");
        LevelCounter logged("Stop after a link loss failed");
        (void)error_code_of([&] { rig.driver->set_connected(true); });
        CHECK(logged.error() >= 1);
    }
}

// #3371: a poll tick can see the GOTO end, and start the settle time, just before the synchronous slew's own wait
// looks. The slew still lands: its settle time runs in full from the end that the call itself sees.
// Falsified by: onstep_telescope_driver.cpp wait_for_slew_complete_locked() "lands" without the settle_.active() half.
TEST_CASE("OnStep goto safety - a synchronous slew whose end a poll tick saw first still settles in full",
          "[onstep][telescope][goto-safety][settle]") {
    Rig rig;
    connect_paused(rig);
    show(rig, "NpEW180#");
    rig.driver->set_slew_settle_time(1);
    auto* mount = rig.mount.get();
    rig.mount->set_on_command([mount](const std::string& c) {
        if (c.rfind(":MS", 0) == 0) mount->set_status(kGotoStatus);
    });
    auto slew = alpacacore::test::async_on_clock(
        rig.clock, [&] { return worker_code_of([&] { rig.driver->slew_to_coordinates(2.0, 20.0); }); });
    CHECK(rig.tick());  // the frame shows the GOTO running
    rig.mount->set_position(2.0, 20.0);
    rig.mount->set_status("NpEW180#");
    const auto landed = rig.clock.now();
    CHECK(rig.tick());  // this tick judges the landing; the slew's wait looks 250 ms later
    CHECK(alpacacore::test::step_until(rig.clock,
                                       [&] { return slew.wait_for(seconds(0)) == std::future_status::ready; },
                                       {.step = milliseconds(250), .limit = seconds(10)}));
    CHECK(slew.get() == 0);
    CHECK(rig.clock.now() - landed == milliseconds(1250));
    CHECK_FALSE(rig.driver->get_slewing());
    rig.mount->set_on_command({});
}

// A synchronous slew waits with the state lock released, so a client can disconnect and reconnect meanwhile. Its wait
// ends with the session it started in: it neither reports that slew done nor judges the new session's state (#3921).
TEST_CASE("OnStep goto safety - a synchronous slew's wait ends with its session", "[onstep][telescope][goto-safety]") {
    Rig rig;
    connect_paused(rig);
    show(rig, "NpEW180#");
    auto* mount = rig.mount.get();
    rig.mount->set_on_command([mount](const std::string& c) {
        if (c.rfind(":MS", 0) == 0) mount->set_status(kGotoStatus);
    });
    bool settling = false;
    SECTION("while the GOTO runs") {}
    SECTION("while it settles") {
        settling = true;
        rig.driver->set_slew_settle_time(5);
    }
    auto slew = alpacacore::test::async_on_clock(
        rig.clock, [&] { return worker_code_of([&] { rig.driver->slew_to_coordinates(2.0, 20.0); }); });
    const auto ended = [&] { return slew.wait_for(seconds(0)) == std::future_status::ready; };
    if (settling) {
        rig.mount->set_position(2.0, 20.0);
        rig.mount->set_status("NpEW180#");
        rig.clock.advance(milliseconds(250));  // the wait's next :GU# shows the landing, and the settle starts
        CHECK(rig.clock.wait_for_woken_settled(seconds(5)));
    }
    CHECK_FALSE(ended());

    rig.driver->set_connected(false);
    rig.driver->set_connected(true);
    CHECK(rig.driver->get_connected());
    rig.mount->set_position(2.0, 20.0);
    rig.mount->set_status("NpEW180#");
    CHECK(alpacacore::test::step_until(rig.clock, ended, {.limit = seconds(10)}));
    CHECK(slew.get() == alpacacore::AlpacaError::NotConnected);
    CHECK(rig.driver->get_connected());
    rig.mount->set_on_command({});
}
