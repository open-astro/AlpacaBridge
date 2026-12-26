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

// OnStep TrackingRate and GuideRate (issue #2214). The rate offsets are in test_onstep_telescope_rate_offsets.cpp.

#include <alpacacore/telescope_driver.h>
#include <alpacacore/util/error_handling.h>

#include <catch2/catch_approx.hpp>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

#include "catch2_compat.h"
#include "driver_rig.h"
#include "onstep_log_probes.h"
#include "onstep_telescope_rig.h"

using Catch::Approx;

namespace {

using alpacacore::test::error_code_of;
using alpacacore::test::onstep_telescope::connect_rates;
using alpacacore::test::onstep_telescope::kCompensatedStatus;
using alpacacore::test::onstep_telescope::kLunarStatus;
using alpacacore::test::onstep_telescope::kNotTrackingStatus;
using alpacacore::test::onstep_telescope::kSettableVersion;
using alpacacore::test::onstep_telescope::kWestStatus;
using alpacacore::test::onstep_telescope::LevelCounter;
using alpacacore::test::onstep_telescope::Rig;
using alpacacore::test::onstep_telescope::show;

}  // namespace

// ── #2214 slice 2: tracking rates and the pulse-guide rate ──────────────────────────────────────────────────────────
// Through the driver's ASCOM members against the loopback OnStepX; what reached the wire is read from its log.
// Firmware facts are from OnStepX af1d26bf (Status.command.cpp, Mount.command.cpp, Guide.command.cpp).

namespace {

const char* const kSolarStatus = "NpOEW180#";
// The King letter 'k' the parser reads. The firmware never sends it (Status.command.cpp emits it only when
// fequal(siderealToHz(trackingRate), 60.136F), but the float converts back to 60.1359978 Hz, 3.8e-6 off, on 10.23a
// and 10.30e alike): a mount on King shows the frame of a sidereal one, kWestStatus, and :GT# says 60.136.
const char* const kKingStatus = "NpkEW180#";
const char* const kCompensatedIdleStatus = "nNprEW180#";

// No relative slack: a rate off by parts in a million is another constant.
Approx exact(double value) { return Approx(value).epsilon(0.0).margin(1e-12); }

}  // namespace

TEST_CASE("OnStepX rates - a reconnect without status waits for fresh rate selections", "[onstep][telescope][rates]") {
    Rig rig(false);
    rig.mount->set_status(kCompensatedStatus);
    {
        std::lock_guard<std::mutex> lock(rig.mount->mutex);
        rig.mount->gx90 = "1.00";
    }
    connect_rates(rig);
    REQUIRE(rig.driver->get_guide_rate().ra == exact(15.0410686 / 3600.0));
    rig.driver->set_connected(false);

    rig.mount->silent_status = true;
    {
        std::lock_guard<std::mutex> lock(rig.mount->mutex);
        rig.mount->gx90.clear();
    }
    connect_rates(rig);
    CHECK(error_code_of([&] { (void)rig.driver->get_tracking_rate(); }) == alpacacore::AlpacaError::DriverException);
    CHECK(error_code_of([&] { (void)rig.driver->get_guide_rate(); }) == alpacacore::AlpacaError::DriverException);

    rig.mount->silent_status = false;
    rig.mount->clear_log();
    show(rig, kCompensatedStatus);
    CHECK(rig.driver->get_tracking_rate() == 0);
    CHECK(rig.mount->count(":GX90#") == 1);
    CHECK(rig.mount->count(":GXTR#") == 1);
}

// Falsified by: parse_status() ignoring the '(' 'O' 'k' letters (every frame would read driveSidereal).
TEST_CASE("OnStepX rates - TrackingRate follows the :GU# rate letter", "[onstep][telescope][rates]") {
    Rig rig;
    connect_rates(rig);
    CHECK(rig.driver->get_tracking_rates() == std::vector<int>{0, 1, 2, 3});
    CHECK(rig.driver->get_tracking_rate() == 0);  // no letter: sidereal
    show(rig, kLunarStatus);
    CHECK(rig.driver->get_tracking_rate() == 1);
    show(rig, kSolarStatus);
    CHECK(rig.driver->get_tracking_rate() == 2);
    show(rig, kKingStatus);
    CHECK(rig.driver->get_tracking_rate() == 3);
    rig.mount->set_gt("60.16427");  // no letter downgrades King only once :GT# confirms (the next case)
    show(rig, kWestStatus, /*full=*/true);
    CHECK(rig.driver->get_tracking_rate() == 0);
    show(rig, "nNp(EW180#");  // the letters do not depend on Tracking being on
    CHECK(rig.driver->get_tracking_rate() == 1);
}

// With tracking compensation on the frame carries 'r' or 't' and no rate letter, so the driver's last known rate
// answers; the slow tick asks :GT# while the mount tracks and compensation is on (or King is known and no letter
// shows), and keeps the rate when the reply is 0 or none of the four.
// Falsified by: tracking_rate_served_locked() answering the frame's (absent) letter while compensation is on (it
// would read sidereal), or the :GT# mapping using a tolerance wider than 0.01 Hz (60.164 would match King).
TEST_CASE("OnStepX rates - a compensation frame keeps the last known rate and :GT# corrects it",
          "[onstep][telescope][rates]") {
    Rig rig;
    connect_rates(rig);
    show(rig, kLunarStatus);
    show(rig, kCompensatedStatus);
    CHECK(rig.driver->get_tracking_rate() == 1);  // the letter is hidden: still lunar
    rig.mount->clear_log();

    show(rig, kCompensatedStatus, /*full=*/false);
    CHECK(rig.mount->count(":GT#") == 0);  // only the slow tick asks
    {
        std::lock_guard<std::mutex> lock(rig.mount->mutex);
        rig.mount->gt = "60.00000";
    }
    show(rig, kCompensatedStatus, /*full=*/true);
    CHECK(rig.mount->count(":GT#") == 1);
    CHECK(rig.driver->get_tracking_rate() == 2);  // solar, from the mount

    for (const char* hz : {"61.50000", "0", "60.15000"}) {  // none of the four, not tracking, 14 mHz off sidereal
        INFO(hz);
        {
            std::lock_guard<std::mutex> lock(rig.mount->mutex);
            rig.mount->gt = hz;
        }
        show(rig, kCompensatedStatus, /*full=*/true);
        CHECK(rig.driver->get_tracking_rate() == 2);
    }
    rig.mount->clear_log();
    show(rig, kCompensatedIdleStatus, /*full=*/true);  // not tracking: no :GT# read
    CHECK(rig.mount->count(":GT#") == 0);
    {
        std::lock_guard<std::mutex> lock(rig.mount->mutex);
        rig.mount->gt = "60.16427";
    }
    show(rig, kCompensatedStatus, /*full=*/true);
    CHECK(rig.driver->get_tracking_rate() == 0);  // sidereal
    {
        std::lock_guard<std::mutex> lock(rig.mount->mutex);
        rig.mount->gt = "60.13600";
    }
    show(rig, kCompensatedStatus, /*full=*/true);
    CHECK(rig.driver->get_tracking_rate() == 3);  // King
}

// The connect reads :GT# too: a mount already on a hidden rate is not taken for sidereal.
// Falsified by: dropping the :GT# read from seed_rate_state_locked() (the compensated mount would read sidereal).
TEST_CASE("OnStepX rates - the connect reads the rate the compensation frame hides", "[onstep][telescope][rates]") {
    Rig rig;
    rig.mount->set_status(kCompensatedStatus);
    {
        std::lock_guard<std::mutex> lock(rig.mount->mutex);
        rig.mount->gt = "57.90000";
    }
    connect_rates(rig);
    CHECK(rig.driver->get_tracking_rate() == 1);
}

// Falsified by: set_tracking_rate() skipping the command (nothing on the wire), skipping the write-through (the
// read right after would still say sidereal), or sending the wrong letter.
TEST_CASE("OnStepX rates - setting the TrackingRate sends the command and reads back at once",
          "[onstep][telescope][rates]") {
    Rig rig;
    connect_rates(rig);
    const std::vector<std::pair<int, const char*>> rates = {{1, ":TL#"}, {2, ":TS#"}, {3, ":TK#"}, {0, ":TQ#"}};
    for (const auto& [rate, command] : rates) {
        INFO(command);
        rig.mount->clear_log();
        rig.driver->set_tracking_rate(rate);
        CHECK(rig.mount->count(command) == 1);
        CHECK(rig.mount->count(":ST") == 0);             // the rate commands only
        CHECK(rig.driver->get_tracking_rate() == rate);  // before any poll saw it
    }
    // The poll that follows says the same, and with compensation on the written rate stands.
    rig.driver->set_tracking_rate(3);
    show(rig, kKingStatus);
    CHECK(rig.driver->get_tracking_rate() == 3);
    show(rig, kCompensatedStatus);
    CHECK(rig.driver->get_tracking_rate() == 3);
    // 0-3 only, before the connection check (ITelescopeV4 DriveRates).
    CHECK(error_code_of([&] { rig.driver->set_tracking_rate(4); }) == alpacacore::AlpacaError::InvalidValue);
    CHECK(error_code_of([&] { rig.driver->set_tracking_rate(-1); }) == alpacacore::AlpacaError::InvalidValue);
    rig.driver->set_connected(false);
    CHECK(error_code_of([&] { rig.driver->set_tracking_rate(4); }) == alpacacore::AlpacaError::InvalidValue);
    CHECK(error_code_of([&] { rig.driver->set_tracking_rate(1); }) == alpacacore::AlpacaError::NotConnected);
}

// The firmware never shows the King letter (see kKingStatus), so a mount on King sends frames with no letter and
// :GT# answers 60.136 Hz. TrackingRate keeps King through them, the rate offsets stay refused under it (ConformU:
// "Setting DeclinationRate in King drive rate did not result in an InvalidOperation error"), and the slow tick's
// :GT# is what sees a change to sidereal, a hand controller's. A letter that does show (lunar, solar) replaces King at
// once, and a mount that is not tracking answers :GT# 0 and is not asked.
// Falsified by: note_status_seen_locked() taking a frame with no letter for sidereal while King is known (the rate
// reads sidereal after the first poll and the offset write goes out); refresh_rate_state_locked() not asking :GT#
// while King is known (the hand controller's change to sidereal is never seen).
TEST_CASE("OnStepX rates - King stays while the frame shows no letter and :GT# says 60.136",
          "[onstep][telescope][rates]") {
    Rig rig;
    connect_rates(rig, kSettableVersion);
    rig.mount->set_gt("60.13600");
    rig.driver->set_tracking_rate(3);
    REQUIRE(rig.driver->get_tracking_rate() == 3);

    SECTION("several polls keep King and the offset writes are InvalidOperation") {
        rig.mount->clear_log();
        for (int tick = 0; tick < 6; ++tick) {
            show(rig, kWestStatus, /*full=*/tick % 2 == 0);
            CHECK(rig.driver->get_tracking_rate() == 3);
        }
        CHECK(rig.mount->count(":GT#") == 3);  // the slow ticks only
        CHECK(error_code_of([&] { rig.driver->set_right_ascension_rate(0.5); }) ==
              alpacacore::AlpacaError::InvalidOperation);
        CHECK(error_code_of([&] { rig.driver->set_declination_rate(0.5); }) ==
              alpacacore::AlpacaError::InvalidOperation);
        CHECK(rig.mount->count(":SXT") == 0);
    }
    SECTION("a hand controller back to sidereal is seen on the next slow tick") {
        show(rig, kWestStatus, /*full=*/true);
        CHECK(rig.driver->get_tracking_rate() == 3);
        rig.mount->set_gt("60.16427");
        show(rig, kWestStatus, /*full=*/false);
        CHECK(rig.driver->get_tracking_rate() == 3);  // not asked yet
        show(rig, kWestStatus, /*full=*/true);
        CHECK(rig.driver->get_tracking_rate() == 0);
        CHECK_NOTHROW(rig.driver->set_right_ascension_rate(0.5));
    }
    SECTION("lunar and solar letters replace King at once") {
        show(rig, kLunarStatus);
        CHECK(rig.driver->get_tracking_rate() == 1);
        rig.driver->set_tracking_rate(3);
        show(rig, kSolarStatus);
        CHECK(rig.driver->get_tracking_rate() == 2);
    }
    SECTION("a mount that is not tracking is not asked") {
        rig.mount->clear_log();
        show(rig, "nNpEW180#", /*full=*/true);
        CHECK(rig.driver->get_tracking_rate() == 3);
        CHECK(rig.mount->count(":GT#") == 0);
    }
}

// A mount that is already tracking on King when the bridge connects: compensation off, the seed's :GT# says 60.136
// and the frames carry no letter. TrackingRate is King after the connect and over the polls.
// Falsified by: note_status_seen_locked() losing its King exception (the connect seed's second
// note_status_seen_locked() call reads sidereal, before any poll).
TEST_CASE("OnStepX rates - connecting to a tracking King mount reads King and keeps it", "[onstep][telescope][rates]") {
    Rig rig(false);
    rig.mount->set_status(kWestStatus);
    rig.mount->set_gt("60.13600");
    connect_rates(rig);
    CHECK(rig.driver->get_tracking_rate() == 3);
    for (int tick = 0; tick < 4; ++tick) {
        show(rig, kWestStatus, /*full=*/tick % 2 == 0);
        CHECK(rig.driver->get_tracking_rate() == 3);
    }
}

// "When tracking is turned on, the mount must use the last selected TrackingRate": :ST60.164275# would set the rate
// back to sidereal on OnStepX (Mount.command.cpp 173-185), :Te# starts tracking at the selected one.
// Falsified by: set_tracking_checked() sending :ST60.164275# on OnStepX (the wire would carry it and no :Te#).
TEST_CASE("OnStepX rates - turning Tracking on sends :Te# and keeps the selected rate", "[onstep][telescope][rates]") {
    Rig rig;
    connect_rates(rig);
    rig.driver->set_tracking_rate(1);
    show(rig, "nNp(EW180#");  // lunar, not tracking
    CHECK_FALSE(rig.driver->get_tracking());
    rig.mount->clear_log();
    rig.driver->set_tracking(true);
    CHECK(rig.mount->count(":Te#") == 1);
    CHECK(rig.mount->count(":ST") == 0);
    CHECK(rig.driver->get_tracking());
    CHECK(rig.driver->get_tracking_rate() == 1);
    show(rig, kLunarStatus);  // the mount tracks, still lunar
    CHECK(rig.driver->get_tracking());
    CHECK(rig.driver->get_tracking_rate() == 1);
    rig.mount->clear_log();
    rig.driver->set_tracking(false);
    CHECK(rig.mount->count(":ST0#") == 1);  // stopping is :ST0# everywhere
}

// Falsified by: set_tracking_checked() sending :Te# on every firmware (OnStep 4.x answers an unknown command 0, so
// Tracking could never be turned on there).
TEST_CASE("OnStep 4.x rates - Tracking on still sends :ST60.164275# and the rate stays sidereal",
          "[onstep][telescope][rates]") {
    Rig rig;
    connect_rates(rig, "4.24s");
    CHECK(rig.driver->get_tracking_rates() == std::vector<int>{0});
    show(rig, "nNpEW180#");
    rig.mount->clear_log();
    rig.driver->set_tracking(true);
    CHECK(rig.mount->count(":ST60.164275#") == 1);
    CHECK(rig.mount->count(":Te#") == 0);
    CHECK(rig.driver->get_tracking_rate() == 0);
    show(rig, kLunarStatus);  // 4.x writes no rate letter; one that appears means nothing there
    CHECK(rig.driver->get_tracking_rate() == 0);
    // Sidereal is accepted and sends nothing; the others are not offered.
    rig.mount->clear_log();
    CHECK_NOTHROW(rig.driver->set_tracking_rate(0));
    CHECK(error_code_of([&] { rig.driver->set_tracking_rate(1); }) == alpacacore::AlpacaError::InvalidValue);
    CHECK(error_code_of([&] { rig.driver->set_tracking_rate(3); }) == alpacacore::AlpacaError::InvalidValue);
    CHECK(rig.mount->count(":T") == 0);
    // The offsets are an OnStepX feature: not offered, never asked.
    CHECK_FALSE(rig.driver->get_can_set_right_ascension_rate());
    CHECK_FALSE(rig.driver->get_can_set_declination_rate());
    CHECK(error_code_of([&] { rig.driver->set_right_ascension_rate(0.1); }) ==
          alpacacore::AlpacaError::PropertyNotImplemented);
    CHECK(error_code_of([&] { rig.driver->set_declination_rate(0.1); }) ==
          alpacacore::AlpacaError::PropertyNotImplemented);
    CHECK(rig.driver->get_right_ascension_rate() == 0.0);
    CHECK(rig.driver->get_declination_rate() == 0.0);
    CHECK(rig.mount->count(":GXT") == 0);
    CHECK(rig.mount->count(":GT#") == 0);
    CHECK(rig.mount->count(":SXT") == 0);
}

// Decision 0010 rule 8: with no :GU# answer since the connect the rate is a value only the mount supplies, so the
// rate getters throw as Tracking does instead of answering sidereal / 0. OnStep 4.x has no rate to read and stays 0.
// Falsified by: tracking_rate_served_locked() falling back to tracking_rate_known_ when no status is held (the
// getters would answer 0).
TEST_CASE("OnStepX rates - the rate getters throw while the connect's :GU# never answered",
          "[onstep][telescope][rates]") {
    Rig rig;
    rig.mount->silent_status = true;
    SECTION("OnStepX") {
        connect_rates(rig);
        REQUIRE(error_code_of([&] { (void)rig.driver->get_tracking(); }) == alpacacore::AlpacaError::DriverException);
        CHECK(error_code_of([&] { (void)rig.driver->get_tracking_rate(); }) ==
              alpacacore::AlpacaError::DriverException);
        CHECK(error_code_of([&] { (void)rig.driver->get_right_ascension_rate(); }) ==
              alpacacore::AlpacaError::DriverException);
        CHECK(error_code_of([&] { (void)rig.driver->get_declination_rate(); }) ==
              alpacacore::AlpacaError::DriverException);
        rig.mount->silent_status = false;
        show(rig, kWestStatus);
        CHECK(rig.driver->get_tracking_rate() == 0);
    }
    SECTION("OnStep 4.x has no rate to read and stays sidereal") {
        connect_rates(rig, "4.24s");
        CHECK(rig.driver->get_tracking_rate() == 0);
        CHECK(rig.driver->get_right_ascension_rate() == 0.0);
    }
}

// The OnTrack model's 't' hides the rate letter just as refraction's 'r' does.
// Falsified by: parse_status() treating only 'r' as compensation (a 't' frame would read sidereal).
TEST_CASE("OnStepX rates - a 't' compensation frame keeps the last known rate", "[onstep][telescope][rates]") {
    Rig rig;
    connect_rates(rig);
    show(rig, kLunarStatus);
    show(rig, "NptEW180#");
    CHECK(rig.driver->get_tracking_rate() == 1);
}

// The pulse-guide rate is :GX90# (a multiple of sidereal) times 15.0410686 arcseconds per second, in degrees per
// second, on both axes; read at connect and again when the :GU# pulse-guide digit changes.
// Falsified by: reading :GX90# only at connect (the digit change would not be followed), reading it on every tick
// (the unchanged-digit count), or not converting to degrees per second.
TEST_CASE("OnStep guide rate - GuideRate follows :GX90# and re-reads when the :GU# pulse-guide digit changes",
          "[onstep][telescope][rates]") {
    Rig rig;
    {
        std::lock_guard<std::mutex> lock(rig.mount->mutex);
        rig.mount->gx90 = "1.00";
    }
    connect_rates(rig);
    const double sidereal = 15.0410686 / 3600.0;
    auto rate = rig.driver->get_guide_rate();
    CHECK(rate.ra == exact(sidereal));
    CHECK(rate.dec == exact(sidereal));
    CHECK_FALSE(rig.driver->get_can_set_guide_rates());
    CHECK(error_code_of([&] { rig.driver->set_guide_rate({sidereal, sidereal}); }) ==
          alpacacore::AlpacaError::PropertyNotImplemented);

    {
        std::lock_guard<std::mutex> lock(rig.mount->mutex);
        rig.mount->gx90 = "2.00";
    }
    rig.mount->clear_log();
    show(rig, "NpEW180#");  // the digit has not changed
    show(rig, "NpEW180#");
    CHECK(rig.mount->count(":GX90#") == 0);
    CHECK(rig.driver->get_guide_rate().ra == exact(sidereal));
    show(rig, "NpEW280#");  // pulse-guide digit 2
    CHECK(rig.mount->count(":GX90#") == 1);
    rate = rig.driver->get_guide_rate();
    CHECK(rate.ra == exact(2.0 * sidereal));
    CHECK(rate.dec == exact(2.0 * sidereal));
    show(rig, "NpEW080#");  // zero is also a rate selection, and it stays selected
    show(rig, "NpEW080#");
    CHECK(rig.mount->count(":GX90#") == 2);
    rig.mount->clear_log();
    CHECK(rig.driver->get_guide_rate().ra == exact(2.0 * sidereal));
    CHECK(rig.mount->count(":") == 0);  // a getter asks the mount nothing
}

// Falsified by: the 4.x gate on the :GX90# read (the command is on OnStep 4.x too, Command.ino:922), by a reply of "0"
// (an unknown command) being taken as a rate, or by a made-up rate for an unknown one (#3921).
TEST_CASE("OnStep guide rate - OnStep 4.x answers :GX90#, and GuideRate throws while the rate is unknown",
          "[onstep][telescope][rates]") {
    const auto require_unknown = [](const Rig& rig) {
        std::string message;
        CHECK(error_code_of([&] { (void)rig.driver->get_guide_rate(); }, &message) ==
              alpacacore::AlpacaError::DriverException);
        CHECK(message.find("GuideRate is unknown") == 0);
        CHECK(rig.driver->get_link_fault().empty());
    };
    SECTION("OnStep 4.x") {
        Rig rig;
        {
            std::lock_guard<std::mutex> lock(rig.mount->mutex);
            rig.mount->gx90 = "0.25";
        }
        connect_rates(rig, "4.24s");
        CHECK(rig.driver->get_guide_rate().ra == exact(0.25 * 15.0410686 / 3600.0));
    }
    SECTION("no :GX90# answer") {
        Rig rig;
        connect_rates(rig);
        require_unknown(rig);
        show(rig, "NpEW280#");  // the digit changes, the read finds nothing again
        require_unknown(rig);
        {
            std::lock_guard<std::mutex> lock(rig.mount->mutex);
            rig.mount->gx90 = "1.00";
        }
        show(rig, "NpEW180#");
        CHECK(rig.driver->get_guide_rate().dec == exact(15.0410686 / 3600.0));
    }
    SECTION("a reply that is not a rate") {
        Rig rig;
        {
            std::lock_guard<std::mutex> lock(rig.mount->mutex);
            rig.mount->gx90 = "fast";
        }
        connect_rates(rig);
        require_unknown(rig);
    }
}

// GuideRate is the mount's :GX90# value, so a latched fault throws it (decision 0009 rule 1).
// Falsified by: get_guide_rate() dropping throw_if_faulted_locked() (it would answer 0.25 x sidereal through the
// fault).
TEST_CASE("OnStep guide rate - GuideRate throws the latched fault", "[onstep][telescope][rates]") {
    Rig rig;
    {
        std::lock_guard<std::mutex> lock(rig.mount->mutex);
        rig.mount->gx90 = "0.25";
    }
    connect_rates(rig);
    CHECK(rig.driver->get_guide_rate().ra == exact(0.25 * 15.0410686 / 3600.0));
    rig.mount->mute = true;
    CHECK(rig.tick());
    CHECK(rig.tick());
    CHECK(rig.tick());  // the third latches the fault
    REQUIRE(rig.driver->get_connected());
    CHECK(error_code_of([&] { (void)rig.driver->get_guide_rate(); }) == alpacacore::AlpacaError::DriverException);
    rig.mount->mute = false;
    CHECK(rig.tick());  // a good tick clears it
    CHECK(rig.driver->get_guide_rate().ra == exact(0.25 * 15.0410686 / 3600.0));
}

// The rate state the poll reads again when the frame changes (#2214): a read that fails for any reason but a lost link
// is logged and keeps what was known, and the tick goes on.
TEST_CASE("OnStepX rates - a poll rate read that fails keeps the rate state", "[onstep][telescope][rates]") {
    Rig rig;
    connect_rates(rig);
    LevelCounter logged(" not read: OnStep response too long");
    SECTION("the pulse-guide rate, on a new pulse-guide digit") {
        {
            std::lock_guard<std::mutex> lock(rig.mount->mutex);
            rig.mount->gx90 = std::string(2000, '1');
        }
        show(rig, "NpEW280#");
    }
    SECTION("the tracking rate, while compensation hides its letter") {
        {
            std::lock_guard<std::mutex> lock(rig.mount->mutex);
            rig.mount->gt = std::string(2000, '6');
        }
        show(rig, kCompensatedStatus, /*full=*/true);
        CHECK(rig.driver->get_tracking_rate() == 0);  // the last known one
    }
    SECTION("the rate offsets, on a changed tracking flag") {
        {
            std::lock_guard<std::mutex> lock(rig.mount->mutex);
            rig.mount->gxtr = std::string(2000, '1');
        }
        show(rig, kNotTrackingStatus);
        CHECK(rig.driver->get_right_ascension_rate() == 0.0);
    }
    CHECK(logged.info() == 1);
    CHECK(rig.driver->get_connected());
}

// A link lost on the read that follows a TrackingRate write, or on the poll's own rate reads, is reported as the lost
// link it is, never swallowed with the read failures that keep the last values.
TEST_CASE("OnStepX rates - a link lost on a rate read is reported", "[onstep][telescope][rates]") {
    Rig rig;
    connect_rates(rig);
    SECTION("the offsets read after a TrackingRate write") {
        rig.server.hang_up_on(":GXTR#");
        CHECK(error_code_of([&] { rig.driver->set_tracking_rate(1); }) == alpacacore::AlpacaError::NotConnected);
    }
    SECTION("the pulse-guide rate, on a new pulse-guide digit") {
        rig.server.hang_up_on(":GX90#");
        rig.mount->set_status("NpEW280#");
        CHECK_FALSE(rig.tick());
    }
    SECTION("the tracking rate, while compensation hides its letter") {
        rig.server.hang_up_on(":GT#");
        rig.mount->set_status(kCompensatedStatus);
        CHECK_FALSE(rig.tick(/*full=*/true));
    }
    SECTION("the rate offsets, on a changed tracking flag") {
        rig.server.hang_up_on(":GXTR#");
        rig.mount->set_status(kNotTrackingStatus);
        CHECK_FALSE(rig.tick());
    }
    CHECK_FALSE(rig.driver->get_connected());
}
