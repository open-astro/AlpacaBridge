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

// OnStep SyncToCoordinates and SyncToAltAz (issues #2214, #3624).

#include <alpacacore/telescope_driver.h>
#include <alpacacore/util/error_handling.h>

#include <catch2/catch_approx.hpp>
#include <cmath>
#include <mutex>

#include "catch2_compat.h"
#include "driver_rig.h"
#include "onstep_telescope_rig.h"

using Catch::Approx;

namespace {

using alpacacore::test::error_code_of;
using alpacacore::test::onstep_telescope::connect_paused;
using alpacacore::test::onstep_telescope::index_of;
using alpacacore::test::onstep_telescope::kGotoStatus;
using alpacacore::test::onstep_telescope::kParkedStatus;
using alpacacore::test::onstep_telescope::kWestStatus;
using alpacacore::test::onstep_telescope::Rig;
using alpacacore::test::onstep_telescope::show;

}  // namespace

// SyncToAltAz converts as SlewToAltAz does and syncs as SyncToCoordinates does. The ITelescopeV4 "may throw if
// Tracking is True" is optional, and plate-solve syncs run while the mount tracks, so it is not refused. A sync moves
// the mount's Alt/Az too, so the served Altitude/Azimuth follow it at once, not at the next full poll tick.
// Falsified by: calling util::check_alt_az_slew() in place of util::check_alt_az_sync() in sync_to_alt_az() (it adds
// GateChecks::check_not_tracking(), so the tracking case would throw), or leaving CanSyncAltAz false, or dropping the
// publish_measurement_locked() call from sync_to_mount_locked() (Altitude/Azimuth would stay at the pre-sync 10/180
// until a tick).
TEST_CASE("OnStep SyncToAltAz - syncs while tracking through :Sr, :Sd and :CM#", "[onstep][telescope][rates]") {
    Rig rig;
    {
        std::lock_guard<std::mutex> lock(rig.mount->mutex);
        rig.mount->alt_text = "+10*00:00#";  // the pre-sync pointing
        rig.mount->az_text = "180*00:00#";
        rig.mount->sync_alt_text = "+45*00:00#";  // what the mount reports once :CM# has synced
        rig.mount->sync_az_text = "135*00:00#";
    }
    connect_paused(rig);
    CHECK(rig.driver->get_can_sync_alt_az());
    REQUIRE(rig.driver->get_tracking());
    CHECK(rig.driver->get_altitude() == Approx(10.0).margin(0.01));
    rig.mount->clear_log();
    CHECK_NOTHROW(rig.driver->sync_to_alt_az(45.0, 135.0));
    const auto commands = rig.mount->commands();
    const auto sr = index_of(commands, ":Sr");
    const auto sd = index_of(commands, ":Sd");
    const auto cm = index_of(commands, ":CM#");
    REQUIRE(cm < commands.size());
    CHECK(sr < sd);
    CHECK(sd < cm);
    CHECK(rig.mount->count(":MS#") == 0);  // a sync, not a slew
    // The target and the served position are the converted RA/Dec, as after SyncToCoordinates.
    // The mount's own read-back now, so within the :Sr/:Sd wire resolution (whole seconds) of the target.
    CHECK(rig.driver->get_right_ascension() ==
          Approx(rig.driver->get_target_right_ascension()).epsilon(0).margin(0.51 / 3600.0));
    CHECK(rig.driver->get_declination() ==
          Approx(rig.driver->get_target_declination()).epsilon(0).margin(0.51 / 3600.0));
    // Alt/Az too, with no tick in between (ConformU read them back right after the sync).
    CHECK(rig.driver->get_altitude() == Approx(45.0).margin(0.01));
    CHECK(rig.driver->get_azimuth() == Approx(135.0).margin(0.01));
    // The slew's opposite rule stays with the slew.
    CHECK(error_code_of([&] { rig.driver->slew_to_alt_az_async(45.0, 135.0); }) ==
          alpacacore::AlpacaError::InvalidOperation);
}

// SyncToCoordinates reads the mount's Alt/Az back the same way.
// Falsified by: dropping the publish_measurement_locked() call from sync_to_mount_locked() (Altitude/Azimuth would
// stay at the pre-sync 10/180 until a tick).
TEST_CASE("OnStep SyncToCoordinates - the served Alt/Az follow the sync without a tick", "[onstep][telescope][rates]") {
    Rig rig;
    {
        std::lock_guard<std::mutex> lock(rig.mount->mutex);
        rig.mount->alt_text = "+10*00:00#";
        rig.mount->az_text = "180*00:00#";
        rig.mount->sync_alt_text = "+45*00:00#";
        rig.mount->sync_az_text = "135*00:00#";
    }
    connect_paused(rig);
    CHECK(rig.driver->get_azimuth() == Approx(180.0).margin(0.01));
    CHECK_NOTHROW(rig.driver->sync_to_coordinates(12.0, 45.0));
    CHECK(rig.driver->get_altitude() == Approx(45.0).margin(0.01));
    CHECK(rig.driver->get_azimuth() == Approx(135.0).margin(0.01));
}

// #3624: the read-back after a sync reports a lost link, as the synchronous slew's end read does, although the mount
// took :CM#. The next call finds the driver disconnected either way; NotConnected says why at once.
// Falsified by: catching every exception in publish_measurement_locked() (the sync would return as if the read had
// worked).
TEST_CASE("OnStep SyncToCoordinates - a link lost during the read-back throws NotConnected",
          "[onstep][telescope][rates][network]") {
    Rig rig;
    rig.connect();
    rig.pause();
    rig.server.hang_up_on(":GA");  // only the read-back reads Alt/Az while the poll is paused
    CHECK(error_code_of([&] { rig.driver->sync_to_coordinates(12.0, 45.0); }) == alpacacore::AlpacaError::NotConnected);
    CHECK(rig.mount->count(":CM#") == 1);  // the mount took the sync first
    CHECK_FALSE(rig.driver->get_connected());
}

// #3624: a read-back that fails with the link still up keeps the sync's RA/Dec write-through, and the sync succeeds.
// Falsified by: dropping the polled_.write() from sync_to_mount_locked() (RA/Dec would stay at the pre-sync values),
// or rethrowing every exception in publish_measurement_locked() (the sync would throw).
TEST_CASE("OnStep SyncToCoordinates - a failed read-back keeps the written RA/Dec", "[onstep][telescope][rates]") {
    Rig rig;
    connect_paused(rig);
    const double alt_before = rig.driver->get_altitude();
    const double az_before = rig.driver->get_azimuth();
    rig.mount->garble_position = true;  // :GRa# answers something that does not parse; the link stays up
    CHECK_NOTHROW(rig.driver->sync_to_coordinates(3.5, 12.25));
    CHECK(rig.mount->count(":CM#") == 1);
    CHECK(rig.driver->get_connected());
    CHECK(std::abs(rig.driver->get_right_ascension() - 3.5) < 1e-9);  // the written values, not a read
    CHECK(std::abs(rig.driver->get_declination() - 12.25) < 1e-9);
    CHECK(rig.driver->get_altitude() == alt_before);  // the read failed before Alt/Az; they stay as they were
    CHECK(rig.driver->get_azimuth() == az_before);
}

// The order SlewToAltAz uses: the arguments (even disconnected), connected, parked, a latched fault, the site, then
// the GOTO check shared with SyncToCoordinates.
// Falsified by: calling check_connected() before util::check_alt_az_sync() in sync_to_alt_az() (the disconnected
// InvalidValue), or dropping the GOTO check from sync_to_mount_locked().
TEST_CASE("OnStep SyncToAltAz - validation order matches SlewToAltAz", "[onstep][telescope][rates]") {
    Rig rig;
    CHECK(error_code_of([&] { rig.driver->sync_to_alt_az(95.0, 10.0); }) == alpacacore::AlpacaError::InvalidValue);
    CHECK(error_code_of([&] { rig.driver->sync_to_alt_az(45.0, 361.0); }) == alpacacore::AlpacaError::InvalidValue);
    CHECK(error_code_of([&] { rig.driver->sync_to_alt_az(45.0, 90.0); }) == alpacacore::AlpacaError::NotConnected);
    connect_paused(rig);
    rig.mount->clear_log();

    SECTION("parked") {
        show(rig, kParkedStatus);
        CHECK(error_code_of([&] { rig.driver->sync_to_alt_az(95.0, 10.0); }) == alpacacore::AlpacaError::InvalidValue);
        CHECK(error_code_of([&] { rig.driver->sync_to_alt_az(45.0, 90.0); }) ==
              alpacacore::AlpacaError::InvalidWhileParked);
        CHECK(error_code_of([&] { rig.driver->slew_to_alt_az_async(45.0, 90.0); }) ==
              alpacacore::AlpacaError::InvalidWhileParked);
        CHECK(rig.mount->count(":CM#") == 0);
    }
    SECTION("a latched fault, after the parked check") {
        rig.mount->mute = true;
        for (int i = 0; i < 3; ++i) CHECK(rig.tick());
        rig.mount->mute = false;
        REQUIRE_FALSE(rig.driver->get_link_fault().empty());
        rig.mount->clear_log();
        CHECK(error_code_of([&] { rig.driver->sync_to_alt_az(95.0, 10.0); }) == alpacacore::AlpacaError::InvalidValue);
        CHECK(error_code_of([&] { rig.driver->sync_to_alt_az(45.0, 90.0); }) ==
              alpacacore::AlpacaError::DriverException);
        CHECK(rig.mount->count(":CM#") == 0);
    }
    SECTION("a GOTO running") {
        show(rig, kGotoStatus);
        CHECK(error_code_of([&] { rig.driver->sync_to_alt_az(45.0, 90.0); }) ==
              alpacacore::AlpacaError::InvalidOperation);
        CHECK(rig.mount->count(":CM#") == 0);
        CHECK(rig.mount->count(":Sr") == 0);
    }
}

// #4050: after a GOTO finishes slewing on the mount but before the next status tick judges the landing, a Sync must
// still be refused with InvalidOperation so it cannot shift the position out from under judge_landing_locked() and
// trigger a false far-miss stop.
TEST_CASE("OnStep SyncToCoordinates - refused while post-GOTO landing check is pending (#4050)",
          "[onstep][telescope][rates]") {
    Rig rig;
    connect_paused(rig);
    REQUIRE_NOTHROW(rig.driver->sync_to_coordinates(5.0, 20.0));
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(5.5, 20.0));
    // Mount reports slewing so goto_seen_slewing_ becomes true.
    show(rig, kGotoStatus);
    REQUIRE(rig.tick());
    // Now the mount reports arrived (not slewing), with the hold window expired, before the poll judges landing.
    rig.clock.advance(std::chrono::seconds(10));
    rig.mount->set_status(kWestStatus);
    rig.mount->clear_log();
    CHECK(error_code_of([&] { rig.driver->sync_to_coordinates(6.0, 20.0); }) ==
          alpacacore::AlpacaError::InvalidOperation);
    CHECK(rig.mount->count(":CM#") == 0);
}
