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

// OnStep RightAscensionRate and DeclinationRate: reads, writes, units and refusals (issue #2214). The position served
// while an offset runs, on firmware with the model, is in test_onstep_telescope_offset_model.cpp.

#include <alpacacore/telescope_driver.h>
#include <alpacacore/util/error_handling.h>

#include <catch2/catch_approx.hpp>
#include <chrono>
#include <cmath>
#include <limits>
#include <mutex>
#include <stdexcept>
#include <string>
#include <utility>
#include <variant>
#include <vector>

#include "catch2_compat.h"
#include "driver_rig.h"
#include "onstep_log_probes.h"
#include "onstep_telescope_rig.h"

using Catch::Approx;

namespace {

using alpacacore::test::error_code_of;
using alpacacore::test::onstep_telescope::connect_rates;
using alpacacore::test::onstep_telescope::index_of;
using alpacacore::test::onstep_telescope::kLunarStatus;
using alpacacore::test::onstep_telescope::kNotTrackingStatus;
using alpacacore::test::onstep_telescope::kSettableVersion;
using alpacacore::test::onstep_telescope::kWestStatus;
using alpacacore::test::onstep_telescope::LevelCounter;
using alpacacore::test::onstep_telescope::Rig;
using alpacacore::test::onstep_telescope::show;
using alpacacore::test::onstep_telescope::ThrowAtLog;
using std::chrono::seconds;

const char* const kHomeResetStatus = "NHpEo180#";  // at home

}  // namespace

// The frame never shows King, so a King set at the hand controller or the web page (or a King mount the bridge
// connected to while it was not tracking) looks sidereal there. The offset setter asks :GT# before it judges: King
// refuses with InvalidOperation and sends no :SXT; sidereal goes through and a rate that is not King is taken as known.
// Falsified by: set_rate_offset() judging tracking_rate_served_locked() without the :GT# read (the King section: the
// write goes out under King and no :GT# is sent; the sidereal section: no :GT# is sent); set_rate_offset() ignoring
// the :GT# answer (the known-King-then-sidereal section: the write is refused); its catch resetting the known rate
// to sidereal (the failed-read section: the write goes out under King).
TEST_CASE("OnStepX rates - a rate offset write confirms the rate with :GT# first", "[onstep][telescope][rates]") {
    Rig rig;
    connect_rates(rig, kSettableVersion);
    rig.mount->set_gt("60.16427");
    show(rig, kWestStatus, /*full=*/true);
    REQUIRE(rig.driver->get_tracking_rate() == 0);

    SECTION("King set at the hand controller is refused and nothing is sent") {
        rig.mount->set_gt("60.13600");
        rig.mount->clear_log();
        CHECK(error_code_of([&] { rig.driver->set_right_ascension_rate(0.5); }) ==
              alpacacore::AlpacaError::InvalidOperation);
        CHECK(rig.mount->count(":GT#") == 1);
        CHECK(rig.mount->count(":SXT") == 0);
        CHECK(rig.driver->get_tracking_rate() == 3);
    }
    SECTION("sidereal answers and the write goes through") {
        rig.mount->set_gt("60.16400");
        rig.mount->clear_log();
        CHECK_NOTHROW(rig.driver->set_declination_rate(0.5));
        CHECK(rig.mount->count(":GT#") == 1);
        CHECK(rig.mount->count(":SXTD") == 1);
    }
    SECTION("a known King rate is replaced by the :GT# answer and the write goes through") {
        rig.driver->set_tracking_rate(3);  // King, set by the driver; the frames carry no letter
        show(rig, kWestStatus);
        REQUIRE(rig.driver->get_tracking_rate() == 3);
        rig.mount->set_gt("60.16400");  // the mount is on sidereal again (a hand controller change)
        rig.mount->clear_log();
        CHECK_NOTHROW(rig.driver->set_right_ascension_rate(0.5));
        CHECK(rig.mount->count(":GT#") == 1);
        CHECK(rig.mount->count(":SXTR") == 1);
        CHECK(rig.driver->get_tracking_rate() == 0);
    }
    SECTION("a :GT# that fails with the link up keeps King, refuses the write and sends no :SXT") {
        rig.driver->set_tracking_rate(3);
        show(rig, kWestStatus);
        REQUIRE(rig.driver->get_tracking_rate() == 3);
        rig.mount->silent_gt = true;
        rig.mount->clear_log();
        CHECK(error_code_of([&] { rig.driver->set_right_ascension_rate(0.5); }) ==
              alpacacore::AlpacaError::InvalidOperation);
        CHECK(rig.mount->count(":GT#") >= 1);
        CHECK(rig.mount->count(":SXT") == 0);
        CHECK(rig.driver->get_tracking_rate() == 3);
        CHECK(rig.driver->get_connected());
    }
}

// The firmware's offsets are arcseconds per sidereal second; ASCOM RightAscensionRate is seconds of RA per sidereal
// second (divided by 15) and DeclinationRate arcseconds per SI second (divided by 0.9972695663). The offsets are
// read-only: CanSet is false and the setters send nothing.
// Falsified by: the RA conversion dividing by 1 or the Dec one dropping the 0.9972695663, or the getters asking the
// mount (a getter's count of wire traffic).
TEST_CASE("OnStepX rates - the rate offsets convert units on the read", "[onstep][telescope][rates]") {
    Rig rig;
    {
        std::lock_guard<std::mutex> lock(rig.mount->mutex);
        rig.mount->gxtr = "30.00000000";  // 2 seconds of RA per sidereal second
        rig.mount->gxtd = "-0.99726957";  // -1 arcsecond per SI second
    }
    connect_rates(rig);
    CHECK_FALSE(rig.driver->get_can_set_right_ascension_rate());
    CHECK_FALSE(rig.driver->get_can_set_declination_rate());
    CHECK(rig.driver->get_right_ascension_rate() == Approx(2.0).margin(1e-6));
    CHECK(rig.driver->get_declination_rate() == Approx(-1.0).margin(1e-6));
    rig.mount->clear_log();
    CHECK(rig.driver->get_right_ascension_rate() == Approx(2.0).margin(1e-6));
    CHECK(rig.mount->count(":") == 0);  // a getter asks the mount nothing
}

// CanSetRightAscensionRate / CanSetDeclinationRate are false, so the setters are PropertyNotImplemented once
// connected, NotConnected before, and neither sends anything (#3614: OnStepX eases small offset changes in firmware).
// Falsified by: a setter that writes :SXTR/:SXTD, throws another code, or skips the connection check.
TEST_CASE("OnStepX rates - the rate offset setters are not implemented and send nothing",
          "[onstep][telescope][rates]") {
    Rig rig;
    SECTION("disconnected") {
        CHECK(error_code_of([&] { rig.driver->set_right_ascension_rate(0.5); }) ==
              alpacacore::AlpacaError::NotConnected);
        CHECK(error_code_of([&] { rig.driver->set_declination_rate(0.5); }) == alpacacore::AlpacaError::NotConnected);
    }
    SECTION("connected") {
        connect_rates(rig);
        CHECK_FALSE(rig.driver->get_can_set_right_ascension_rate());
        CHECK_FALSE(rig.driver->get_can_set_declination_rate());
        rig.mount->clear_log();
        CHECK(error_code_of([&] { rig.driver->set_right_ascension_rate(0.5); }) ==
              alpacacore::AlpacaError::PropertyNotImplemented);
        CHECK(error_code_of([&] { rig.driver->set_declination_rate(0.5); }) ==
              alpacacore::AlpacaError::PropertyNotImplemented);
        CHECK(error_code_of([&] { rig.driver->set_right_ascension_rate(0.0); }) ==
              alpacacore::AlpacaError::PropertyNotImplemented);
        CHECK(rig.mount->count(":SXTR") == 0);
        CHECK(rig.mount->count(":SXTD") == 0);
        CHECK(rig.mount->count(":") == 0);
    }
}

// The mount's rate offsets (set at the handset, read at connect or by the poll) are not modelled: the served position
// is the polled frame, so it does not drift between polls however long the frame ages inside the link bound.
// Falsified by: get_right_ascension() / get_declination() / DeviceState extrapolating the frame by the stored offset
// and the elapsed time.
TEST_CASE("OnStepX rates - a non-zero mount offset does not move the served position between polls",
          "[onstep][telescope][rates]") {
    Rig rig;
    {
        std::lock_guard<std::mutex> lock(rig.mount->mutex);
        rig.mount->gxtr = "15.00000000";
        rig.mount->gxtd = "0.99726957";
    }
    connect_rates(rig);
    REQUIRE(rig.tick(false));
    const double ra = rig.driver->get_right_ascension();
    const double dec = rig.driver->get_declination();
    REQUIRE(rig.driver->get_right_ascension_rate() == Approx(1.0).margin(1e-6));
    REQUIRE(rig.driver->get_declination_rate() == Approx(1.0).margin(1e-6));

    rig.clock.advance(seconds(10));  // no tick: inside the link bound, the frame only ages
    CHECK(rig.driver->get_right_ascension() == Approx(ra).epsilon(0.0).margin(1e-9));
    CHECK(rig.driver->get_declination() == Approx(dec).epsilon(0.0).margin(1e-9));
    double state_ra = -1.0;
    double state_dec = -1.0;
    for (const auto& entry : rig.driver->get_device_state()) {
        if (entry.name == "RightAscension") {
            state_ra = std::get<double>(entry.value);
        }
        if (entry.name == "Declination") {
            state_dec = std::get<double>(entry.value);
        }
    }
    CHECK(state_ra == Approx(ra).epsilon(0.0).margin(1e-9));
    CHECK(state_dec == Approx(dec).epsilon(0.0).margin(1e-9));
}

// ITelescopeV4: reading either rate returns zero unless TrackingRate is driveSidereal.
// Falsified by: dropping the sidereal condition from either getter (the stored offset would be served on lunar).
TEST_CASE("OnStepX rates - the offsets read zero while TrackingRate is not sidereal", "[onstep][telescope][rates]") {
    Rig rig;
    {
        std::lock_guard<std::mutex> lock(rig.mount->mutex);
        rig.mount->gxtr = "15.00000000";
        rig.mount->gxtd = "0.99726957";
    }
    connect_rates(rig);
    CHECK(rig.driver->get_right_ascension_rate() == Approx(1.0).margin(1e-6));
    show(rig, kLunarStatus);
    CHECK(rig.driver->get_right_ascension_rate() == 0.0);
    CHECK(rig.driver->get_declination_rate() == 0.0);
    rig.mount->clear_log();
    show(rig, kWestStatus);  // sidereal again: the offsets were never reset
    CHECK(rig.driver->get_right_ascension_rate() == Approx(1.0).margin(1e-6));
    CHECK(rig.driver->get_declination_rate() == Approx(1.0).margin(1e-6));
    // A TrackingRate write to the same rate does not touch them.
    rig.driver->set_tracking_rate(0);
    CHECK(rig.driver->get_right_ascension_rate() == Approx(1.0).margin(1e-6));
    CHECK(rig.mount->count(":SXT") == 0);
}

// Falsified by: set_tracking_rate() dropping its read_rate_offsets_locked() (the getter would keep the old offset).
TEST_CASE("OnStepX rates - the offsets are read again after a TrackingRate write", "[onstep][telescope][rates]") {
    Rig rig;
    {
        std::lock_guard<std::mutex> lock(rig.mount->mutex);
        rig.mount->gxtr = "15.00000000";
    }
    connect_rates(rig);
    CHECK(rig.driver->get_right_ascension_rate() == Approx(1.0).margin(1e-6));
    {
        std::lock_guard<std::mutex> lock(rig.mount->mutex);
        rig.mount->gxtr = "30.00000000";
    }
    rig.mount->clear_log();
    rig.driver->set_tracking_rate(0);
    CHECK(rig.mount->count(":GXTR#") == 1);
    CHECK(rig.driver->get_right_ascension_rate() == Approx(2.0).margin(1e-6));
}

// OnStepX keeps applying the offsets on a lunar/solar/King rate (Mount.cpp 476-515, af1d26bf) while the getters read
// 0 and writes are refused, so a rate change zeroes both first (as the Sky-Watcher driver does).
// Falsified by: set_tracking_rate() dropping the :SXTR,0#/:SXTD,0# (the offsets would stay on the mount), or sending
// them with zero offsets.
TEST_CASE("OnStepX rates - changing the TrackingRate zeroes non-zero offsets first", "[onstep][telescope][rates]") {
    Rig rig;
    connect_rates(rig);
    rig.mount->clear_log();
    rig.driver->set_tracking_rate(1);  // zero offsets: nothing to clear
    CHECK(rig.mount->count(":SXT") == 0);
    {
        std::lock_guard<std::mutex> lock(rig.mount->mutex);
        rig.mount->gxtr = "7.50000000";  // the mount runs offsets (set at the handset); the next read finds them
        rig.mount->gxtd = "0.49863478";
    }
    rig.driver->set_tracking_rate(0);  // back to sidereal: the offsets are read
    CHECK(rig.driver->get_right_ascension_rate() == Approx(0.5).margin(1e-6));
    rig.mount->clear_log();
    rig.driver->set_tracking_rate(0);  // same rate: kept
    CHECK(rig.mount->count(":SXT") == 0);
    rig.driver->set_tracking_rate(1);
    const auto commands = rig.mount->commands();
    const auto tr = index_of(commands, ":SXTR,0.000000#");
    const auto td = index_of(commands, ":SXTD,0.000000#");
    const auto tl = index_of(commands, ":TL#");
    REQUIRE(tr < commands.size());
    REQUIRE(td < commands.size());
    REQUIRE(tl < commands.size());
    CHECK(tr < tl);
    CHECK(td < tl);
    rig.driver->set_tracking_rate(0);
    CHECK(rig.driver->get_right_ascension_rate() == 0.0);
    CHECK(rig.driver->get_declination_rate() == 0.0);
}

// A 0 from :SXTR/:SXTD is a refusal, read rather than drained (#1379), with the :GE# reason.
// Falsified by: set_rate_offset() ignoring the reply (the write would report success).
TEST_CASE("OnStepX rates - a refused rate offset throws with the :GE# reason", "[onstep][telescope][rates]") {
    Rig rig;
    connect_rates(rig, kSettableVersion);
    rig.mount->refuse(":SXT", "15#");
    for (const bool ra : {true, false}) {
        try {
            if (ra) {
                rig.driver->set_right_ascension_rate(0.5);
            } else {
                rig.driver->set_declination_rate(0.5);
            }
            FAIL("a refused rate offset was accepted");
        } catch (const alpacacore::AlpacaException& ex) {
            CHECK(ex.error_code() == alpacacore::AlpacaError::InvalidOperation);
            CHECK(std::string(ex.what()).find("refused by the mount (target below the horizon limit)") !=
                  std::string::npos);
        }
    }
    CHECK(rig.driver->get_right_ascension_rate() == 0.0);  // nothing was taken
}

// The rate offsets are writable on OnStepX 10.30 from patch 'd', on 10.31 and later and on 11 and later (OnStepX
// 79d8e42de, #3815); every other :GVN# reply, 10.30c (a build from the 10 minutes before the bump to 10.30d too), older
// OnStepX, OnStep 4.x, a reply with no version and an unparseable one, stays read-only: Can* false, the setters not
// implemented, nothing sent. Can* is false while disconnected, whatever the mount runs.
// Falsified by: rate_offsets_settable_version() accepting 10.30c ('c' >= 'd' flipped to 'b'), rejecting 10.30d ('d'
// to 'e'), rejecting 10.31 (minor > 30 to > 31) or 11.0 (major > 10 dropped), accepting a letter past 'z' (the
// patch <= 'z' check dropped), or can_set_rate_offsets() answering from onstepx_ alone.
TEST_CASE("OnStepX rates - the rate offsets are writable from OnStepX 10.30d and read-only on anything older",
          "[onstep][telescope][rates]") {
    const std::vector<std::pair<const char*, bool>> versions = {
        {"10.30d", true},  {"10.30e", true},  {"10.30z", true},      {"10.31a", true},  {"10.40b", true},
        {"11.0a", true},   {"12.1c", true},   {"10.30c", false},     {"10.30a", false}, {"10.30", false},
        {"10.30#", false}, {"10.30D", false}, {"10.29z", false},     {"10.24c", false}, {"10.23a", false},
        {"10.3d", false},  {"10.", false},    {"10", false},         {"9.99z", false},  {"4.24s", false},
        {"", false},       {"junk", false},   {"1000000.0a", false}, {"10.30{", false}, {"10.30dfoo", false},
        {"10.31?", false}, {"11junk", false}, {"11.", false},        {"10.31", true}};
    for (const auto& [version, settable] : versions) {
        CAPTURE(version, settable);
        Rig rig;
        CHECK_FALSE(rig.driver->get_can_set_right_ascension_rate());
        CHECK_FALSE(rig.driver->get_can_set_declination_rate());
        connect_rates(rig, version);
        CHECK(rig.driver->get_can_set_right_ascension_rate() == settable);
        CHECK(rig.driver->get_can_set_declination_rate() == settable);
        rig.mount->clear_log();
        if (settable) {
            rig.driver->set_right_ascension_rate(0.5);
            rig.driver->set_declination_rate(0.5);
            CHECK(rig.mount->count(":SXTR,") == 1);
            CHECK(rig.mount->count(":SXTD,") == 1);
        } else {
            CHECK(error_code_of([&] { rig.driver->set_right_ascension_rate(0.5); }) ==
                  alpacacore::AlpacaError::PropertyNotImplemented);
            CHECK(error_code_of([&] { rig.driver->set_declination_rate(0.5); }) ==
                  alpacacore::AlpacaError::PropertyNotImplemented);
            CHECK(rig.mount->count(":SXT") == 0);
        }
        rig.driver->set_connected(false);
        CHECK_FALSE(rig.driver->get_can_set_right_ascension_rate());
        CHECK_FALSE(rig.driver->get_can_set_declination_rate());
        // A reconnect to firmware that differs: the answer follows the new session.
        connect_rates(rig, settable ? "10.23a" : kSettableVersion);
        CHECK(rig.driver->get_can_set_declination_rate() == !settable);
    }
}

// ASCOM RightAscensionRate is seconds of RA per sidereal second (x 15 for the firmware's arcseconds), DeclinationRate
// arcseconds per SI second (x 0.9972695663 for arcseconds per sidereal second); a read divides back.
// Falsified by: the RA conversion multiplying by 1 or the Dec one dropping the 0.9972695663 (the wire values change),
// or the getters not dividing back.
TEST_CASE("OnStepX rates - the rate offsets convert units on the wire and on the read", "[onstep][telescope][rates]") {
    Rig rig;
    {
        std::lock_guard<std::mutex> lock(rig.mount->mutex);
        rig.mount->gxtr = "30.00000000";  // 2 seconds of RA per sidereal second
        rig.mount->gxtd = "-0.99726957";  // -1 arcsecond per SI second
    }
    connect_rates(rig, kSettableVersion);
    CHECK(rig.driver->get_right_ascension_rate() == Approx(2.0).margin(1e-6));
    CHECK(rig.driver->get_declination_rate() == Approx(-1.0).margin(1e-6));

    rig.mount->clear_log();
    rig.driver->set_right_ascension_rate(0.5);
    rig.driver->set_declination_rate(2.0);
    const auto commands = rig.mount->commands();
    CHECK(index_of(commands, ":SXTR,7.500000#") < commands.size());
    CHECK(index_of(commands, ":SXTD,1.994539#") < commands.size());
    CHECK(rig.driver->get_right_ascension_rate() == Approx(0.5).margin(1e-6));  // read back from the mount
    CHECK(rig.driver->get_declination_rate() == Approx(2.0).margin(1e-6));
    CHECK(rig.mount->count(":GXTR#") >= 1);
    CHECK(rig.mount->count(":GXTD#") >= 1);
    rig.mount->clear_log();
    rig.driver->set_right_ascension_rate(1.0);  // 1 RA second per sidereal second: 15 arcseconds
    rig.driver->set_declination_rate(1.0);      // 1 arcsecond per SI second: 0.99727 per sidereal second
    CHECK(rig.mount->count(":SXTR,15.000000#") == 1);
    CHECK(rig.mount->count(":SXTD,0.997270#") == 1);
    rig.driver->set_right_ascension_rate(-0.25);
    CHECK(rig.driver->get_right_ascension_rate() == Approx(-0.25).margin(1e-6));
    rig.mount->clear_log();
    CHECK(rig.driver->get_right_ascension_rate() == Approx(-0.25).margin(1e-6));
    CHECK(rig.mount->count(":") == 0);  // a getter asks the mount nothing
}

// The firmware clamps beyond +/-1800 arcseconds per sidereal second without saying so, so the driver refuses the
// request itself, before the connection check.
// Falsified by: dropping the range check (121 s/s would send :SXTR,1815.000000# and the mount would clamp it) or
// moving it after check_connected() (the disconnected calls would read NotConnected).
TEST_CASE("OnStepX rates - a rate beyond the firmware's limit is InvalidValue, before the connection check",
          "[onstep][telescope][rates]") {
    Rig rig;
    const auto invalid = [&](auto&& call) { return error_code_of(call) == alpacacore::AlpacaError::InvalidValue; };
    SECTION("disconnected") {
        CHECK(invalid([&] { rig.driver->set_right_ascension_rate(121.0); }));
        CHECK(invalid([&] { rig.driver->set_right_ascension_rate(-121.0); }));
        CHECK(invalid([&] { rig.driver->set_declination_rate(1805.0); }));  // x 0.9972695663 = 1800.07
        CHECK(invalid([&] { rig.driver->set_declination_rate(-1805.0); }));
        CHECK(invalid([&] { rig.driver->set_right_ascension_rate(std::nan("")); }));
        CHECK(invalid([&] { rig.driver->set_declination_rate(std::numeric_limits<double>::infinity()); }));
        CHECK(error_code_of([&] { rig.driver->set_right_ascension_rate(120.0); }) ==
              alpacacore::AlpacaError::NotConnected);
        CHECK(error_code_of([&] { rig.driver->set_declination_rate(1804.0); }) ==
              alpacacore::AlpacaError::NotConnected);
    }
    SECTION("connected to read-only firmware") {
        connect_rates(rig, "10.23a");
        rig.mount->clear_log();
        CHECK(invalid([&] { rig.driver->set_right_ascension_rate(121.0); }));
        CHECK(invalid([&] { rig.driver->set_declination_rate(-1805.0); }));
        CHECK(rig.mount->count(":SXT") == 0);
    }
    SECTION("connected") {
        connect_rates(rig, kSettableVersion);
        rig.mount->clear_log();
        CHECK(invalid([&] { rig.driver->set_right_ascension_rate(121.0); }));
        CHECK(invalid([&] { rig.driver->set_declination_rate(-1805.0); }));
        CHECK(rig.mount->count(":SXT") == 0);
        rig.driver->set_right_ascension_rate(120.0);  // exactly the limit
        rig.driver->set_declination_rate(-1804.0);    // x 0.9972695663 = -1799.07
        CHECK(rig.mount->count(":SXTR,1800.000000#") == 1);
        CHECK(rig.mount->count(":SXTD,-1799.07") == 1);
    }
}

// The order after the value and the connection: a latched fault (three failed polls), then TrackingRate
// not sidereal (InvalidOperation, ITelescopeV4), which also reads both offsets as zero.
// Falsified by: dropping refuse_while_faulted_locked() from set_rate_offset() (the fault case would send :SXTR), or the
// sidereal condition from it (the lunar write would go out).
TEST_CASE(
    "OnStepX rates - the offsets read zero and refuse writes while TrackingRate is not sidereal or the link is faulted",
    "[onstep][telescope][rates]") {
    Rig rig;
    {
        std::lock_guard<std::mutex> lock(rig.mount->mutex);
        rig.mount->gxtr = "15.00000000";
        rig.mount->gxtd = "0.99726957";
    }
    SECTION("a latched fault") {
        connect_rates(rig, kSettableVersion);
        rig.mount->garble_position = true;  // the poll's :GRa# no longer parses: three failed ticks latch the fault
        for (int i = 0; i < 3; ++i) {
            REQUIRE(rig.tick(false));
        }
        REQUIRE_FALSE(rig.driver->get_link_fault().empty());
        rig.mount->clear_log();
        CHECK(error_code_of([&] { rig.driver->set_right_ascension_rate(0.5); }) ==
              alpacacore::AlpacaError::DriverException);
        CHECK(error_code_of([&] { rig.driver->set_declination_rate(0.5); }) ==
              alpacacore::AlpacaError::DriverException);
        try {  // the member's own refusal (refuse_while_faulted_locked()), not the rate getter's, names it
            rig.driver->set_declination_rate(0.5);
            FAIL("a write on a faulted link was accepted");
        } catch (const alpacacore::AlpacaException& ex) {
            CHECK(std::string(ex.what()).rfind("DeclinationRate: OnStep mount communications compromised", 0) == 0);
        }
        CHECK(rig.mount->count(":SXT") == 0);
    }
    SECTION("TrackingRate lunar") {
        connect_rates(rig, kSettableVersion);
        CHECK(rig.driver->get_right_ascension_rate() == Approx(1.0).margin(1e-6));
        show(rig, kLunarStatus);
        CHECK(rig.driver->get_right_ascension_rate() == 0.0);
        CHECK(rig.driver->get_declination_rate() == 0.0);
        rig.mount->clear_log();
        CHECK(error_code_of([&] { rig.driver->set_right_ascension_rate(0.5); }) ==
              alpacacore::AlpacaError::InvalidOperation);
        CHECK(error_code_of([&] { rig.driver->set_declination_rate(0.5); }) ==
              alpacacore::AlpacaError::InvalidOperation);
        CHECK(rig.mount->count(":SXT") == 0);
    }
}

// OnStepX zeroes both offsets on every home reset (a find home, the boot, the unpark path): the poll reads them again
// when the frame's rate, tracking, parked or at-home flags differ from the previous frame's, and only then.
// Falsified by: dropping the RateWatch comparison from refresh_rate_state_locked() (no re-read after the unpark), or
// comparing nothing (a read on every tick).
TEST_CASE("OnStepX rates - the offsets are read again when the parked or at-home flags change",
          "[onstep][telescope][rates]") {
    Rig rig;
    {
        std::lock_guard<std::mutex> lock(rig.mount->mutex);
        rig.mount->gxtr = "15.00000000";
    }
    rig.mount->set_status("NPHEo180#");  // parked at home before the connect
    connect_rates(rig);
    CHECK(rig.driver->get_right_ascension_rate() == Approx(1.0).margin(1e-6));
    rig.mount->clear_log();
    show(rig, "NPHEo180#");
    show(rig, "NPHEo180#");
    CHECK(rig.mount->count(":GXTR#") == 0);  // the same frame: nothing to read again
    {
        std::lock_guard<std::mutex> lock(rig.mount->mutex);
        rig.mount->gxtr = "0.00000000";  // unpark: the home reset zeroed them
        rig.mount->gxtd = "0.00000000";
    }
    show(rig, kHomeResetStatus);  // unparked, still at home
    CHECK(rig.mount->count(":GXTR#") == 1);
    CHECK(rig.mount->count(":GXTD#") == 1);
    CHECK(rig.driver->get_right_ascension_rate() == 0.0);
    {
        std::lock_guard<std::mutex> lock(rig.mount->mutex);
        rig.mount->gxtr = "15.00000000";
    }
    show(rig, kWestStatus);  // leaves home
    CHECK(rig.mount->count(":GXTR#") == 2);
    CHECK(rig.driver->get_right_ascension_rate() == Approx(1.0).margin(1e-6));
    show(rig, kNotTrackingStatus);  // tracking off
    CHECK(rig.mount->count(":GXTR#") == 3);
    show(rig, kLunarStatus);  // the rate
    CHECK(rig.mount->count(":GXTR#") == 4);
    show(rig, kLunarStatus);
    CHECK(rig.mount->count(":GXTR#") == 4);
}

// A failed offset read keeps the previous values and does not end the tick (the pier settings' rule).
// Falsified by: read_rate_offsets_locked() zeroing the offsets on an unparsable reply.
TEST_CASE("OnStepX rates - an offset read that does not parse keeps the previous values",
          "[onstep][telescope][rates]") {
    Rig rig;
    {
        std::lock_guard<std::mutex> lock(rig.mount->mutex);
        rig.mount->gxtr = "15.00000000";
    }
    connect_rates(rig);
    {
        std::lock_guard<std::mutex> lock(rig.mount->mutex);
        rig.mount->gxtr.clear();  // an unknown command's "0"
    }
    show(rig, kHomeResetStatus);
    CHECK(rig.driver->get_right_ascension_rate() == Approx(1.0).margin(1e-6));
    CHECK(rig.driver->get_link_fault().empty());
}

// The offsets read after a TrackingRate write: a read that times out keeps the previous values, and the write does not
// fail for it.
TEST_CASE("OnStepX rates - an offset read after a TrackingRate write that times out keeps the previous values",
          "[onstep][telescope][rates]") {
    Rig rig;
    {
        std::lock_guard<std::mutex> lock(rig.mount->mutex);
        rig.mount->gxtr = "15.00000000";
    }
    connect_rates(rig);
    auto* mount = rig.mount.get();
    rig.mount->set_on_command([mount](const std::string& c) { mount->mute = c == ":GXTR#"; });
    LevelCounter logged("Rate offset");  // "Rate offsets not read ..."
    REQUIRE_NOTHROW(rig.driver->set_tracking_rate(0));
    CHECK(rig.driver->get_right_ascension_rate() == Approx(1.0).margin(1e-6));
    CHECK(logged.info() == 1);
    CHECK(rig.mount->count(":GXTR#") >= 2);  // the connect's read and the one after the write
    rig.mount->set_on_command({});
}

// A TrackingRate change that zeroes the offsets keeps the zeros it wrote: a read-back that times out cannot bring the
// old offset back, so the next change has nothing to zero.
// Falsified by: set_tracking_rate() storing anything but 0.0 after the zeroing write (the next change would send
// :SXTR/:SXTD again).
TEST_CASE("OnStepX rates - a TrackingRate change keeps the zeroed offsets when the read-back times out",
          "[onstep][telescope][rates]") {
    Rig rig;
    {
        std::lock_guard<std::mutex> lock(rig.mount->mutex);
        rig.mount->gxtr = "15.00000000";
    }
    connect_rates(rig);
    REQUIRE(rig.driver->get_right_ascension_rate() == Approx(1.0).margin(1e-6));
    auto* mount = rig.mount.get();
    rig.mount->set_on_command([mount](const std::string& c) { mount->mute = c == ":GXTR#"; });
    REQUIRE_NOTHROW(rig.driver->set_tracking_rate(1));
    rig.mount->set_on_command({});
    rig.mount->mute = false;
    CHECK(rig.mount->count(":SXTR,0.000000#") == 1);
    rig.mount->clear_log();
    rig.driver->set_tracking_rate(0);
    CHECK(rig.mount->count(":SXT") == 0);
    CHECK(rig.driver->get_right_ascension_rate() == 0.0);
}

// The rate offsets read back after a write: a read that times out keeps what the driver wrote, and the write does not
// fail for it. A link lost on that read is reported as the lost link it is.
// Falsified by: set_rate_offset() storing nothing before the read-back (the getter would read 0), letting the
// read-back's failure out of the setter, or swallowing a lost link with the other failures.
TEST_CASE("OnStepX rates - a rate-offset read-back that times out keeps the written value, a lost link is reported",
          "[onstep][telescope][rates]") {
    Rig rig;
    connect_rates(rig, kSettableVersion);
    SECTION("a timeout") {
        auto* mount = rig.mount.get();
        rig.mount->set_on_command([mount](const std::string& c) { mount->mute = c == ":GXTR#" || c == ":GXTD#"; });
        LevelCounter logged("Rate offset");  // "Rate offset read-back failed ..."
        REQUIRE_NOTHROW(rig.driver->set_right_ascension_rate(0.01));
        CHECK(rig.driver->get_right_ascension_rate() == Approx(0.01));
        CHECK(logged.info() == 1);
        rig.mount->set_on_command(nullptr);
        rig.mount->mute = false;
    }
    SECTION("a lost link") {
        rig.server.hang_up_on(":GXTR#");
        CHECK(error_code_of([&] { rig.driver->set_right_ascension_rate(0.01); }) ==
              alpacacore::AlpacaError::NotConnected);
        REQUIRE_FALSE(rig.driver->get_connected());
        CHECK_FALSE(rig.driver->get_can_set_right_ascension_rate());
        CHECK_FALSE(rig.driver->get_can_set_declination_rate());
    }
}

// The setter's :GT# read ends the write only when the link is lost (decision 0009); any other failure of it keeps the
// known rate and the write goes on.
// Falsified by: the catch in set_rate_offset() rethrowing every failure, not only a lost link (the second section
// throws).
TEST_CASE("OnStepX rates - a rate offset write's :GT# read ends it only when the link is lost",
          "[onstep][telescope][rates]") {
    Rig rig;
    connect_rates(rig, kSettableVersion);
    show(rig, kWestStatus, /*full=*/true);
    SECTION("a lost link throws") {
        rig.server.hang_up_on(":GT#");
        CHECK_THROWS(rig.driver->set_right_ascension_rate(0.5));
        CHECK_FALSE(rig.driver->get_connected());
    }
    SECTION("any other failure keeps the known rate and the write goes on") {
        const ThrowAtLog at("CMD :GT#", [] { throw std::runtime_error("read refused"); });
        rig.mount->clear_log();
        CHECK_NOTHROW(rig.driver->set_declination_rate(0.5));
        CHECK(at.fired());
        CHECK(rig.mount->count(":SXTD") == 1);
    }
}
