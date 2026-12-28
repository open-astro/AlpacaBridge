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

// OnStep SideOfPier, DestinationSideOfPier, CanSetPierSide and AlignmentMode (issue #2179).

#include <alpacacore/telescope_driver.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/vendor/onstep/onstep_telescope_driver.h>

#include <atomic>
#include <catch2/catch_approx.hpp>
#include <cmath>
#include <cstddef>
#include <mutex>
#include <string>

#include "catch2_compat.h"
#include "driver_rig.h"
#include "onstep_log_probes.h"
#include "onstep_telescope_rig.h"

namespace onstep = alpacacore::vendor::onstep;
using Catch::Approx;

namespace {

using alpacacore::test::error_code_of;
using alpacacore::test::onstep_telescope::connect_paused;
using alpacacore::test::onstep_telescope::connect_rates;
using alpacacore::test::onstep_telescope::elapse;
using alpacacore::test::onstep_telescope::index_of;
using alpacacore::test::onstep_telescope::kEastStatus;
using alpacacore::test::onstep_telescope::kGotoStatus;
using alpacacore::test::onstep_telescope::kNotTrackingStatus;
using alpacacore::test::onstep_telescope::kParkedStatus;
using alpacacore::test::onstep_telescope::kThirdOfAnHour;
using alpacacore::test::onstep_telescope::kWestStatus;
using alpacacore::test::onstep_telescope::LevelCounter;
using alpacacore::test::onstep_telescope::place;
using alpacacore::test::onstep_telescope::Rig;
using alpacacore::test::onstep_telescope::set_pier;
using alpacacore::test::onstep_telescope::show;

}  // namespace

// ── Pier side (#2179) ─────────────────────────────────────────────────────────────────────────────────────────────
// A scripted OnStepX 10.23a with the settings of the HM-17 rig: preferred side Best, flips on, meridian limits 60/60
// min, RA axis +/-180 degrees. The status letters: `E` mount type GEM, then `T` pier east, `W` pier west or `o` none.

namespace {

const char* const kNoSideStatus = "NpEo180#";  // pier side none
const char* const kHomeStatus = "NHpEo180#";   // at home, no side

// An RA that has hour angle `ha_hours` now.
double ra_for(Rig& rig, double ha_hours) {
    double ra = std::fmod(rig.driver->get_sidereal_time() - ha_hours, 24.0);
    return ra < 0.0 ? ra + 24.0 : ra;
}

}  // namespace

// The mount's letter, not the hour angle: OnStepX Best stays on the west side past the meridian (HM-17, step B of
// #2179), and the east side before it (step E).
// Falsified by: get_side_of_pier() computing from the hour-angle sign (West at HA +20 min would read East).
TEST_CASE("OnStep pier side - SideOfPier follows the :GU# letter on both sides of HA 0",
          "[onstep][telescope][pierside]") {
    Rig rig(false);
    connect_paused(rig);
    place(rig, kThirdOfAnHour, kWestStatus);
    CHECK(rig.driver->get_side_of_pier() == 1);
    place(rig, -kThirdOfAnHour, kEastStatus);
    CHECK(rig.driver->get_side_of_pier() == 0);
    place(rig, -kThirdOfAnHour, kWestStatus);
    CHECK(rig.driver->get_side_of_pier() == 1);
    place(rig, kThirdOfAnHour, kEastStatus);
    CHECK(rig.driver->get_side_of_pier() == 0);
}

// Falsified by: the letter branch also answering for `o`, or the fallback losing the hour-angle rule.
TEST_CASE("OnStep pier side - SideOfPier falls back to the hour-angle rule when the mount reports no side",
          "[onstep][telescope][pierside]") {
    Rig rig(false);
    connect_paused(rig);
    place(rig, 1.0, kNoSideStatus);
    CHECK(rig.driver->get_side_of_pier() == 0);
    place(rig, -1.0, kNoSideStatus);
    CHECK(rig.driver->get_side_of_pier() == 1);
    place(rig, -1.0, "NpE180#");  // firmware that sends no side letter at all
    CHECK(rig.driver->get_side_of_pier() == 1);
}

// Untested firmware and mount types keep the old answer: the letter is served only on an OnStepX German mount.
// Falsified by: dropping the `onstepx_` or `is_gem` condition from get_side_of_pier()'s letter branch.
TEST_CASE("OnStep pier side - SideOfPier keeps the hour-angle rule on OnStep 4.x and on a fork mount",
          "[onstep][telescope][pierside]") {
    SECTION("OnStep 4.x German mount") {
        Rig rig(false);
        rig.mount->version = "4.24s";
        connect_paused(rig);
        place(rig, kThirdOfAnHour, kWestStatus);
        CHECK(rig.driver->get_side_of_pier() == 0);
        place(rig, -kThirdOfAnHour, kEastStatus);
        CHECK(rig.driver->get_side_of_pier() == 1);
    }
    SECTION("OnStepX fork mount") {
        Rig rig(false);
        connect_paused(rig);
        place(rig, kThirdOfAnHour, "NpKW180#");
        CHECK(rig.driver->get_side_of_pier() == 0);
        place(rig, -kThirdOfAnHour, "NpKT180#");
        CHECK(rig.driver->get_side_of_pier() == 1);
    }
}

// AlignmentMode answers from the mount-type letter of the polled :GU# frame, with no device I/O (#2214). Alt-alt has no
// ASCOM value and is answered AltAz, as clients treat it the same way. A frame with no type letter is not a
// supported firmware's answer (OnStepX writes E/K/A/L, 4.x E/K/A) and throws DriverException (decision 0010 rule 8).
// Falsified by: get_alignment_mode() returning a constant, ignoring the type letter, mapping 'L' to anything but
// AltAz, or answering GermanPolar for a frame with no type letter.
TEST_CASE("OnStep AlignmentMode - answers from the :GU# mount type", "[onstep][telescope][unit]") {
    Rig rig(false);
    connect_paused(rig);
    SECTION("fork K is Polar") {
        place(rig, 1.0, "NpKW180#");
        CHECK(rig.driver->get_alignment_mode() == alpacacore::AlignmentMode::Polar);
    }
    SECTION("alt-az A is AltAz") {
        place(rig, 1.0, "NpAo180#");
        CHECK(rig.driver->get_alignment_mode() == alpacacore::AlignmentMode::AltAz);
    }
    SECTION("alt-alt L is AltAz") {
        place(rig, 1.0, "NpLo180#");
        CHECK(rig.driver->get_alignment_mode() == alpacacore::AlignmentMode::AltAz);
    }
    SECTION("GEM E is GermanPolar") {
        place(rig, 1.0, "NpEW180#");
        CHECK(rig.driver->get_alignment_mode() == alpacacore::AlignmentMode::GermanPolar);
    }
    SECTION("a frame with no type letter throws DriverException") {
        place(rig, 1.0, "Np180#");
        CHECK(error_code_of([&] { (void)rig.driver->get_alignment_mode(); }) ==
              alpacacore::AlpacaError::DriverException);
    }
}

// OnStep 4.x sends the type letter too (Command.ino writes E, K or A), so a fork frame reads Polar there.
// Falsified by: get_alignment_mode() gated on OnStepX (is_onstepx_version()).
TEST_CASE("OnStep AlignmentMode - OnStep 4.x reports the mount type", "[onstep][telescope][unit]") {
    Rig rig(false);
    rig.mount->version = "4.24s";
    connect_paused(rig);
    place(rig, 1.0, "NpKW180#");
    CHECK(rig.driver->get_alignment_mode() == alpacacore::AlignmentMode::Polar);
}

// A fork frame must not leak a non-GEM answer once the driver is disconnected.
// Falsified by: a driver that keeps serving the polled frame after set_connected(false).
TEST_CASE("OnStep AlignmentMode - a disconnected driver reports GermanPolar", "[onstep][telescope][unit]") {
    Rig rig(false);
    connect_paused(rig);
    place(rig, 1.0, "NpKW180#");
    REQUIRE(rig.driver->get_alignment_mode() == alpacacore::AlignmentMode::Polar);
    rig.driver->set_connected(false);
    CHECK(rig.driver->get_alignment_mode() == alpacacore::AlignmentMode::GermanPolar);
}

// Rig steps B, D and E of #2179, and the home start of step A, through the driver, with the settings the mount
// answers.
// Falsified by: get_destination_side_of_pier() answering from the hour-angle sign (B, E and A would be wrong), or
// ignoring the preferred side (D would read West).
TEST_CASE("OnStep pier side - DestinationSideOfPier models the firmware's choice", "[onstep][telescope][pierside]") {
    Rig rig(false);
    SECTION("B: Best on the west side stays West at HA +20 min") {
        set_pier(rig, "B");
        connect_paused(rig);
        place(rig, -0.5, kWestStatus);
        CHECK(rig.driver->get_destination_side_of_pier(ra_for(rig, kThirdOfAnHour), 30.0) == 1);
    }
    SECTION("D: East preferred flips a west mount to East at HA +20 min") {
        set_pier(rig, "E");
        connect_paused(rig);
        place(rig, -0.5, kWestStatus);
        CHECK(rig.driver->get_destination_side_of_pier(ra_for(rig, kThirdOfAnHour), 30.0) == 0);
    }
    SECTION("E: Best on the east side stays East at HA -20 min") {
        set_pier(rig, "B");
        connect_paused(rig);
        place(rig, 0.5, kEastStatus);
        CHECK(rig.driver->get_destination_side_of_pier(ra_for(rig, -kThirdOfAnHour), 30.0) == 0);
    }
    SECTION("A: Best at home goes West at HA -20 min") {
        set_pier(rig, "B");
        connect_paused(rig);
        place(rig, 6.0, kHomeStatus);
        CHECK(rig.driver->get_destination_side_of_pier(ra_for(rig, -kThirdOfAnHour), 30.0) == 1);
    }
    SECTION("Best stays on either side 50 minutes into its 60 minute allowance") {
        set_pier(rig, "B");
        connect_paused(rig);
        place(rig, -0.5, kWestStatus);
        CHECK(rig.driver->get_destination_side_of_pier(ra_for(rig, 50.0 / 60.0), 30.0) == 1);
        place(rig, 0.5, kEastStatus);
        CHECK(rig.driver->get_destination_side_of_pier(ra_for(rig, -50.0 / 60.0), 30.0) == 0);
    }
    SECTION("Auto starts from West beyond six hours of current hour angle") {
        set_pier(rig, "A");
        connect_paused(rig);
        place(rig, 7.0, kEastStatus);
        CHECK(rig.driver->get_destination_side_of_pier(ra_for(rig, kThirdOfAnHour), 30.0) == 1);
    }
    SECTION("Best at latitude zero uses the northern west axis") {
        set_pier(rig, "B");
        connect_paused(rig);
        rig.driver->set_site_latitude(0.0);
        place(rig, 7.0, kEastStatus);
        // From axes (105, 30), East needs 105 degrees on axis 1. West at (180, 120) needs at most 90.
        CHECK(rig.driver->get_destination_side_of_pier(ra_for(rig, 0.0), 60.0) == 1);
    }
    SECTION("Best on West past the west limit takes East") {
        set_pier(rig, "B");
        connect_paused(rig);
        place(rig, 0.5, kWestStatus);
        CHECK(rig.driver->get_destination_side_of_pier(ra_for(rig, 2.0), 30.0) == 0);
    }
    SECTION("a site in the southern hemisphere uses the southern west axis") {
        Rig southern(true);  // the configured site is at latitude -33.9
        set_pier(southern, "B");
        connect_paused(southern);
        southern.mount->point_at(southern.driver->get_sidereal_time(), 0.0, -30.0);
        southern.mount->set_status(kHomeStatus);
        REQUIRE(southern.tick());
        CHECK(southern.driver->get_destination_side_of_pier(ra_for(southern, -kThirdOfAnHour), -30.0) == 1);
    }
}

// The hour-angle rule is the fallback: settings the mount does not answer, a fork mount, a target no side reaches.
// Falsified by: the model answering with default settings, or a -1 from the model being returned.
TEST_CASE("OnStep pier side - DestinationSideOfPier falls back to the hour-angle rule",
          "[onstep][telescope][pierside]") {
    Rig rig(false);
    SECTION(":GX96# not answered") {
        connect_paused(rig);
        place(rig, -0.5, kWestStatus);
        // Best would stay West; the hour-angle rule says East for HA +20 min.
        CHECK(rig.driver->get_destination_side_of_pier(ra_for(rig, kThirdOfAnHour), 30.0) == 0);
        CHECK(rig.driver->get_destination_side_of_pier(ra_for(rig, -kThirdOfAnHour), 30.0) == 1);
        CHECK(rig.mount->count(":GX94") == 0);  // the read stopped at :GX96#
    }
    SECTION("a limit that does not parse") {
        set_pier(rig, "B");
        {
            std::lock_guard<std::mutex> lock(rig.mount->mutex);
            rig.mount->gxe9 = "sixty";
        }
        connect_paused(rig);
        place(rig, -0.5, kWestStatus);
        CHECK(rig.driver->get_destination_side_of_pier(ra_for(rig, kThirdOfAnHour), 30.0) == 0);
        CHECK_FALSE(rig.driver->get_can_set_pier_side());
    }
    SECTION("a fork mount") {
        set_pier(rig, "B");
        connect_paused(rig);
        place(rig, -0.5, "NpKo180#");
        CHECK(rig.driver->get_destination_side_of_pier(ra_for(rig, kThirdOfAnHour), 30.0) == 0);
    }
    SECTION("no side reaches the target") {
        set_pier(rig, "B");
        {
            std::lock_guard<std::mutex> lock(rig.mount->mutex);
            rig.mount->gxee_min = "-90";
            rig.mount->gxee_max = "90";
        }
        connect_paused(rig);
        place(rig, 0.0, kEastStatus);
        // HA +8 h is beyond +/-90 degrees on the east side and beyond the west side's range: the firmware would
        // refuse the GOTO, and the hour-angle rule answers East.
        CHECK(rig.driver->get_destination_side_of_pier(ra_for(rig, 8.0), 30.0) == 0);
    }
}

// The poll reads the settings again every tenth tick, so a preference changed at a handset is followed.
// Falsified by: no refresh in the poll (the cache would stay on B), or a refresh on every tick (the count check).
TEST_CASE("OnStep pier side - the poll refreshes the settings every tenth tick", "[onstep][telescope][pierside]") {
    Rig rig(false);
    set_pier(rig, "B");
    connect_paused(rig);
    place(rig, -0.5, kWestStatus);
    const double target = ra_for(rig, kThirdOfAnHour);
    CHECK(rig.driver->get_destination_side_of_pier(target, 30.0) == 1);  // Best stays West

    set_pier(rig, "E");  // changed at the handset
    const auto reads_before = rig.mount->count(":GX96");
    for (int tick = 1; tick < 10; ++tick) {
        REQUIRE(onstep::poll_status_tick_for_testing(*rig.driver, tick));
    }
    CHECK(rig.mount->count(":GX96") == reads_before);
    CHECK(rig.driver->get_destination_side_of_pier(target, 30.0) == 1);  // not read yet
    REQUIRE(onstep::poll_status_tick_for_testing(*rig.driver, 10));
    CHECK(rig.mount->count(":GX96") == reads_before + 1);
    CHECK(rig.driver->get_destination_side_of_pier(target, 30.0) == 0);  // East preferred now

    // A failed refresh keeps the previous settings.
    set_pier(rig, "");
    REQUIRE(onstep::poll_status_tick_for_testing(*rig.driver, 20));
    CHECK(rig.driver->get_destination_side_of_pier(target, 30.0) == 0);
    CHECK(rig.driver->get_can_set_pier_side());
}

// Falsified by: any one of the conditions being dropped from can_set_pier_side_locked().
TEST_CASE("OnStep pier side - CanSetPierSide needs OnStepX, a GEM, flips on and a read preferred side",
          "[onstep][telescope][pierside]") {
    Rig rig(false);
    SECTION("the full set") {
        set_pier(rig, "B");
        CHECK_FALSE(rig.driver->get_can_set_pier_side());  // disconnected
        connect_paused(rig);
        CHECK(rig.driver->get_can_set_pier_side());
        rig.driver->set_connected(false);
        CHECK_FALSE(rig.driver->get_can_set_pier_side());
    }
    SECTION("the other letters") {
        for (const char* letter : {"E", "W", "A"}) {
            Rig other(false);
            set_pier(other, letter);
            connect_paused(other);
            INFO(letter);
            CHECK(other.driver->get_can_set_pier_side());
        }
    }
    SECTION("flips off") {
        set_pier(rig, "E", "0 N");
        connect_paused(rig);
        CHECK_FALSE(rig.driver->get_can_set_pier_side());
    }
    SECTION("a fork mount") {
        set_pier(rig, "B");
        rig.mount->set_status("NpKo180#");
        connect_paused(rig);
        CHECK_FALSE(rig.driver->get_can_set_pier_side());
    }
    SECTION("OnStep 4.x") {
        set_pier(rig, "B");
        {
            std::lock_guard<std::mutex> lock(rig.mount->mutex);
            rig.mount->version = "4.24s";
        }
        connect_paused(rig);
        CHECK_FALSE(rig.driver->get_can_set_pier_side());
        CHECK(rig.mount->count(":GX96") == 0);  // never asked
    }
    SECTION(":GX96# not answered") {
        connect_paused(rig);
        CHECK_FALSE(rig.driver->get_can_set_pier_side());
    }
}

// The flip is the mount's own one-command GOTO to the current position on the other side.
// Falsified by: the :SX96 preference juggle or a :Sr/:Sd/:MS# re-slew coming back, Slewing not set, or the targets
// changing.
TEST_CASE("OnStep pier side - SideOfPier to the east sends :MNe# and nothing else", "[onstep][telescope][pierside]") {
    Rig rig(false);
    set_pier(rig, "B");
    connect_paused(rig);
    place(rig, kThirdOfAnHour, kWestStatus);
    rig.driver->set_target_right_ascension(5.0);
    rig.driver->set_target_declination(10.0);
    rig.mount->clear_log();

    REQUIRE_NOTHROW(rig.driver->set_side_of_pier(0));

    CHECK(rig.mount->count(":MNe#") == 1);
    CHECK(rig.mount->count(":MNw#") == 0);
    CHECK(rig.mount->count(":SX96") == 0);
    CHECK(rig.mount->count(":Sr") == 0);
    CHECK(rig.mount->count(":Sd") == 0);
    CHECK(rig.mount->count(":MS#") == 0);
    CHECK(rig.driver->get_slewing());
    CHECK(rig.driver->get_target_right_ascension() == Approx(5.0));
    CHECK(rig.driver->get_target_declination() == Approx(10.0));
    CHECK(rig.driver->get_can_set_pier_side());
}

// Falsified by: the west flip sending :MNe#, or going through :SX96/:MS#.
TEST_CASE("OnStep pier side - SideOfPier to the west sends :MNw#", "[onstep][telescope][pierside]") {
    Rig rig(false);
    set_pier(rig, "B");
    connect_paused(rig);
    place(rig, -kThirdOfAnHour, kEastStatus);
    rig.mount->clear_log();
    REQUIRE_NOTHROW(rig.driver->set_side_of_pier(1));
    CHECK(rig.mount->count(":MNw#") == 1);
    CHECK(rig.mount->count(":MNe#") == 0);
    CHECK(rig.mount->count(":SX96") == 0);
    CHECK(rig.mount->count(":MS#") == 0);
}

// #4018: the flip is a GOTO, so its landing starts the settle time. While it runs the site is refused, as during any
// other GOTO.
TEST_CASE("OnStep pier side - Slewing stays true for SlewSettleTime after a flip (#4018)",
          "[onstep][telescope][pierside][settle]") {
    Rig rig(false);
    set_pier(rig, "B");
    connect_paused(rig);
    place(rig, kThirdOfAnHour, kWestStatus);
    rig.driver->set_slew_settle_time(10);
    REQUIRE_NOTHROW(rig.driver->set_side_of_pier(0));
    show(rig, kGotoStatus);
    REQUIRE(rig.driver->get_slewing());
    CHECK(error_code_of([&] { rig.driver->set_site_latitude(10.0); }) == alpacacore::AlpacaError::InvalidOperation);
    show(rig, kEastStatus);  // the flip has landed
    CHECK(rig.driver->get_side_of_pier() == 0);
    CHECK(rig.driver->get_slewing());
    elapse(rig, std::chrono::seconds(9));
    CHECK(rig.driver->get_slewing());
    elapse(rig, std::chrono::seconds(1));
    CHECK_FALSE(rig.driver->get_slewing());
}

// The :GU# of another command can show the landing before the poll that starts the settle time.
TEST_CASE("OnStep pier side - a PulseGuide between the landing and its poll is refused with a settle time (#4113)",
          "[onstep][telescope][pierside][settle]") {
    Rig rig(false);
    set_pier(rig, "B");
    connect_paused(rig);
    place(rig, kThirdOfAnHour, kWestStatus);
    rig.driver->set_slew_settle_time(10);
    REQUIRE_NOTHROW(rig.driver->set_side_of_pier(0));
    show(rig, kGotoStatus);
    rig.clock.advance(std::chrono::seconds(3));        // past the slew grace; the paused poll takes no tick
    rig.mount->set_status(kEastStatus);                // the flip has landed, and no poll has seen it
    REQUIRE_NOTHROW(rig.driver->set_side_of_pier(0));  // reads the landing, and has nothing to send
    CHECK(rig.driver->get_slewing());
    CHECK(error_code_of([&] { rig.driver->pulse_guide(2, 500); }) == alpacacore::AlpacaError::InvalidOperation);
    CHECK(rig.mount->count(":Mge") == 0);
}

// Falsified by: a refused flip reporting success, leaving Slewing true, or sending a follow-up command.
TEST_CASE("OnStep pier side - a refused flip raises and Slewing stays false", "[onstep][telescope][pierside]") {
    Rig rig(false);
    set_pier(rig, "B");
    connect_paused(rig);
    place(rig, kThirdOfAnHour, kWestStatus);
    {
        std::lock_guard<std::mutex> lock(rig.mount->mutex);
        rig.mount->mn_reply = "6";  // outside limits
    }
    rig.mount->clear_log();
    CHECK(error_code_of([&] { rig.driver->set_side_of_pier(0); }) == alpacacore::AlpacaError::InvalidOperation);
    const auto commands = rig.mount->commands();
    const auto flip = index_of(commands, ":MNe#");
    REQUIRE(flip < commands.size());
    CHECK(rig.mount->count(":MNe#") == 1);
    CHECK(rig.mount->count(":SX96") == 0);
    CHECK(rig.mount->count(":MS#") == 0);
    for (std::size_t i = flip + 1; i < commands.size(); ++i) {
        CHECK(commands[i].rfind(":S", 0) != 0);  // no setting is written after the refusal
    }
    CHECK_FALSE(rig.driver->get_slewing());
}

// Falsified by: an empty flip reply being taken as accepted, the slew hold staying armed, or send_goto_locked()
// throwing a refusal (InvalidOperation) or naming ":MS#" instead of the flip's command for an empty reply.
TEST_CASE("OnStep pier side - a flip that gets no reply fails with a driver error that names :MNe#",
          "[onstep][telescope][pierside]") {
    Rig rig(false);
    set_pier(rig, "B");
    connect_paused(rig);
    place(rig, kThirdOfAnHour, kWestStatus);
    {
        std::lock_guard<std::mutex> lock(rig.mount->mutex);
        rig.mount->mn_reply = "";
    }
    rig.mount->clear_log();
    try {
        rig.driver->set_side_of_pier(0);
        FAIL("a flip with no reply was accepted");
    } catch (const alpacacore::AlpacaException& ex) {
        CHECK(ex.error_code() == alpacacore::AlpacaError::DriverException);
        const std::string message = ex.what();
        CHECK(message.find("no :MNe# reply before the timeout") != std::string::npos);
        CHECK(message.find(":MS#") == std::string::npos);
    }
    CHECK(rig.mount->count(":MNe#") == 1);
    CHECK_FALSE(rig.driver->get_slewing());
}

// At home OnStepX overrides the requested side with the target's hour angle, so the flip is not sent.
// Falsified by: the no-side check being dropped (a :MNe# would go out at home).
TEST_CASE("OnStep pier side - SideOfPier is refused while the mount reports no pier side",
          "[onstep][telescope][pierside]") {
    Rig rig(false);
    set_pier(rig, "B");
    connect_paused(rig);
    place(rig, kThirdOfAnHour, "NpEo180#");  // tracking, no GOTO, not parked, no pier side
    rig.mount->clear_log();
    CHECK(error_code_of([&] { rig.driver->set_side_of_pier(0); }) == alpacacore::AlpacaError::InvalidOperation);
    CHECK(rig.mount->count(":MN") == 0);
    CHECK(rig.mount->count(":SX96") == 0);
    CHECK(rig.mount->count(":MS#") == 0);
}

// Falsified by: the already-there check being dropped (a flip would be sent for nothing).
TEST_CASE("OnStep pier side - SideOfPier to the side the mount is on sends nothing", "[onstep][telescope][pierside]") {
    Rig rig(false);
    set_pier(rig, "B");
    connect_paused(rig);
    place(rig, kThirdOfAnHour, kWestStatus);
    rig.mount->clear_log();
    REQUIRE_NOTHROW(rig.driver->set_side_of_pier(1));
    CHECK(rig.mount->count(":MN") == 0);
    CHECK(rig.mount->count(":MS#") == 0);
    CHECK(rig.mount->count(":Sr") == 0);
    CHECK_FALSE(rig.driver->get_slewing());
}

// Falsified by: any refusal moving after the first command is sent, or the value check following the connection check.
TEST_CASE("OnStep pier side - SideOfPier refusals send nothing", "[onstep][telescope][pierside]") {
    Rig rig(false);
    set_pier(rig, "B");
    const auto nothing_sent = [&] {
        CHECK(rig.mount->count(":MN") == 0);
        CHECK(rig.mount->count(":SX96") == 0);
        CHECK(rig.mount->count(":Sr") == 0);
        CHECK(rig.mount->count(":MS#") == 0);
    };

    SECTION("a value other than 0 or 1 is InvalidValue, also while disconnected") {
        CHECK(error_code_of([&] { rig.driver->set_side_of_pier(2); }) == alpacacore::AlpacaError::InvalidValue);
        CHECK(error_code_of([&] { rig.driver->set_side_of_pier(-1); }) == alpacacore::AlpacaError::InvalidValue);
        CHECK(error_code_of([&] { rig.driver->set_side_of_pier(0); }) == alpacacore::AlpacaError::NotConnected);
        connect_paused(rig);
        CHECK(error_code_of([&] { rig.driver->set_side_of_pier(2); }) == alpacacore::AlpacaError::InvalidValue);
        nothing_sent();
    }
    SECTION("parked") {
        connect_paused(rig);
        place(rig, 0.3, kParkedStatus);
        CHECK(error_code_of([&] { rig.driver->set_side_of_pier(0); }) == alpacacore::AlpacaError::InvalidWhileParked);
        nothing_sent();
    }
    SECTION("Tracking off") {
        connect_paused(rig);
        place(rig, 0.3, kNotTrackingStatus);
        CHECK(error_code_of([&] { rig.driver->set_side_of_pier(0); }) == alpacacore::AlpacaError::InvalidOperation);
        nothing_sent();
    }
    SECTION("a GOTO running") {
        connect_paused(rig);
        place(rig, 0.3, kGotoStatus);
        CHECK(error_code_of([&] { rig.driver->set_side_of_pier(0); }) == alpacacore::AlpacaError::InvalidOperation);
        nothing_sent();
    }
    SECTION("a side that cannot reach the position") {
        connect_paused(rig);
        place(rig, -2.0, kWestStatus);  // 2 h east of the meridian: beyond the 1 h east limit
        try {
            rig.driver->set_side_of_pier(0);
            FAIL("SideOfPier to the east was accepted past the east limit");
        } catch (const alpacacore::AlpacaException& ex) {
            CHECK(ex.error_code() == alpacacore::AlpacaError::InvalidOperation);
            CHECK(std::string(ex.what()).find("east side cannot reach") != std::string::npos);
        }
        nothing_sent();
    }
    SECTION("CanSetPierSide false: PropertyNotImplemented") {
        set_pier(rig, "");  // :GX96# not answered
        connect_paused(rig);
        place(rig, 0.3, kWestStatus);
        CHECK(error_code_of([&] { rig.driver->set_side_of_pier(0); }) ==
              alpacacore::AlpacaError::PropertyNotImplemented);
        nothing_sent();
    }
}

// Decision 0010 rule 8: a connected AlignmentMode with no :GU# answer since the connect is a value only the mount
// supplies, so it throws instead of answering GermanPolar.
// Falsified by: alignment_mode_locked() returning GermanPolar when no status is held (the mount_type_seen_ check
// dropped).
TEST_CASE("OnStep AlignmentMode - throws DriverException while the connect's :GU# never answered",
          "[onstep][telescope][unit]") {
    Rig rig;
    rig.mount->silent_status = true;
    connect_rates(rig);
    CHECK(error_code_of([&] { (void)rig.driver->get_alignment_mode(); }) == alpacacore::AlpacaError::DriverException);
    rig.mount->silent_status = false;
    show(rig, kWestStatus);
    CHECK(rig.driver->get_alignment_mode() == alpacacore::AlignmentMode::GermanPolar);
}

// A latched fault throws from AlignmentMode as from SideOfPier (decision 0009 rule 1).
// Falsified by: alignment_mode_locked() dropping the fault check (it would answer the last letter through the fault).
TEST_CASE("OnStep AlignmentMode - a latched fault throws", "[onstep][telescope][unit]") {
    Rig rig;
    connect_rates(rig);
    show(rig, kWestStatus);
    CHECK(rig.driver->get_alignment_mode() == alpacacore::AlignmentMode::GermanPolar);
    rig.mount->mute = true;
    CHECK(rig.tick());
    CHECK(rig.tick());
    CHECK(rig.tick());  // the third latches the fault
    REQUIRE(rig.driver->get_connected());
    CHECK(error_code_of([&] { (void)rig.driver->get_alignment_mode(); }) == alpacacore::AlpacaError::DriverException);
    rig.mount->mute = false;
    CHECK(rig.tick());  // a good tick clears it
    CHECK(rig.driver->get_alignment_mode() == alpacacore::AlignmentMode::GermanPolar);
}

// The model's other two preferences: West and Auto start from their own side, not the current one as Best does.
TEST_CASE("OnStep pier side - West and Auto preferences start from their own side", "[onstep][telescope][pierside]") {
    Rig rig(false);
    SECTION("West preferred takes West for a target east of the meridian, where Best stays East") {
        set_pier(rig, "W");
        connect_paused(rig);
        place(rig, 0.5, kEastStatus);
        CHECK(rig.driver->get_destination_side_of_pier(ra_for(rig, -kThirdOfAnHour), 30.0) == 1);
    }
    SECTION("Auto within 6 h of the meridian takes East, where Best stays West") {
        set_pier(rig, "A");
        connect_paused(rig);
        place(rig, -0.5, kWestStatus);
        CHECK(rig.driver->get_destination_side_of_pier(ra_for(rig, kThirdOfAnHour), 30.0) == 0);
    }
}

// The tenth-tick refresh compares the six settings it read with the ones held: the same ones are not logged again,
// and a change in the last of them (the RA-axis maximum) is.
TEST_CASE("OnStep pier side - an unchanged refresh is not logged again and a changed one is",
          "[onstep][telescope][pierside]") {
    Rig rig(false);
    set_pier(rig, "B");
    connect_paused(rig);
    LevelCounter logged("Pier-side settings: ");
    const auto reads = rig.mount->count(":GXEw");
    REQUIRE(onstep::poll_status_tick_for_testing(*rig.driver, 10));
    CHECK(rig.mount->count(":GXEw") == reads + 1);  // all six were read again
    CHECK(logged.info() == 0);
    {
        std::lock_guard<std::mutex> lock(rig.mount->mutex);
        rig.mount->gxee_max = "170";
    }
    REQUIRE(onstep::poll_status_tick_for_testing(*rig.driver, 20));
    CHECK(logged.info() == 1);
}

// A flips switch or an RA-axis limit that does not parse leaves the settings unknown, and the connect says which.
TEST_CASE("OnStep pier side - a flips switch or an axis limit that does not parse leaves the settings unknown",
          "[onstep][telescope][pierside]") {
    Rig rig(false);
    SECTION(":GX94#") {
        set_pier(rig, "B", "x");
        LevelCounter logged(":GX94# did not answer");
        connect_paused(rig);
        CHECK(logged.info() == 1);
    }
    SECTION(":GXEe#") {
        set_pier(rig, "B");
        {
            std::lock_guard<std::mutex> lock(rig.mount->mutex);
            rig.mount->gxee_min = "west";
        }
        LevelCounter logged(":GXEe#/:GXEw# did not answer");
        connect_paused(rig);
        CHECK(logged.info() == 1);
    }
    CHECK_FALSE(rig.driver->get_can_set_pier_side());
}

// The tenth tick's pier-side refresh that loses the link ends the tick: no publish (#2179).
TEST_CASE("OnStep pier side - a tenth-tick refresh that loses the link ends the tick",
          "[onstep][telescope][pierside]") {
    Rig rig(false);
    set_pier(rig, "B");
    connect_paused(rig);
    std::atomic<int> published{0};
    onstep::seams_for_testing(*rig.driver).status_poll_after_sample.set([&] { published.fetch_add(1); });
    rig.server.hang_up_on(":GX96#");
    CHECK_FALSE(onstep::poll_status_tick_for_testing(*rig.driver, 10));
    onstep::seams_for_testing(*rig.driver).status_poll_after_sample.set(nullptr);
    CHECK(published.load() == 0);
    CHECK_FALSE(rig.driver->get_connected());
}
