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

// What an OnStep connect reads and what the driver does with what it could not read: the site, the status, the
// identity, the clock and the settings (issues #1893, #1895, #2885).

#include <alpacacore/telescope_driver.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/vendor/onstep/onstep_protocol_wrapper.h>
#include <alpacacore/vendor/onstep/onstep_telescope_driver.h>

#include <atomic>
#include <catch2/catch_approx.hpp>
#include <chrono>
#include <cmath>
#include <functional>
#include <mutex>
#include <stdexcept>
#include <string>
#include <system_error>
#include <thread>
#include <utility>
#include <vector>

#include "catch2_compat.h"
#include "driver_rig.h"
#include "onstep_log_probes.h"
#include "onstep_telescope_rig.h"

namespace onstep = alpacacore::vendor::onstep;
using Catch::Approx;

namespace {

using alpacacore::test::error_code_of;
using alpacacore::test::thrown_by;
using alpacacore::test::onstep_telescope::connect_paused;
using alpacacore::test::onstep_telescope::contains;
using alpacacore::test::onstep_telescope::has_entry;
using alpacacore::test::onstep_telescope::LevelCounter;
using alpacacore::test::onstep_telescope::Rig;
using alpacacore::test::onstep_telescope::set_pier;
using alpacacore::test::onstep_telescope::ThrowAtLog;
using std::chrono::seconds;

}  // namespace

TEST_CASE("OnStep snapshot - the site getters throw until the site is known", "[onstep][telescope][snapshot]") {
    Rig rig(/*with_site=*/false);
    rig.mount->garble_site = true;  // the connect cannot read the mount's site
    rig.connect();
    rig.pause();
    for (const auto& read : std::vector<std::function<void()>>{[&] { (void)rig.driver->get_site_latitude(); },
                                                               [&] { (void)rig.driver->get_site_longitude(); }}) {
        try {
            read();
            FAIL("a site getter answered a site nobody set or read");
        } catch (const alpacacore::AlpacaException& ex) {
            CHECK(ex.error_code() == alpacacore::AlpacaError::InvalidOperation);
            CHECK(std::string(ex.what()).find("Invalid OnStep site info response") != std::string::npos);
        }
    }
    // A client write makes that coordinate known; the other stays unknown.
    rig.clock.advance(seconds(3));  // past the site retry delay: the write's own pair read fails again
    rig.driver->set_site_latitude(12.5);
    CHECK(rig.driver->get_site_latitude() == 12.5);
    CHECK(error_code_of([&] { (void)rig.driver->get_site_longitude(); }) == alpacacore::AlpacaError::InvalidOperation);
    // The poll's full tick retries the pair once the mount answers it.
    rig.mount->garble_site = false;
    rig.clock.advance(seconds(3));
    REQUIRE(rig.tick(true));
    CHECK(std::abs(rig.driver->get_site_longitude() - (-74.0)) < 1e-9);  // west-positive on the wire
}

// The connect's seed feeds no fault latch (#2495; before, each failed read counted, so such a mount connected with
// the fault latched): a mount that passes the handshake but answers none of the seed's reads connects with no fault,
// and the getters refuse "not available" (DriverException, decision 0010 rule 8) until a probe answers.
TEST_CASE(
    "OnStep snapshot - a mount that answers none of the connect's seed reads connects unfaulted, with nothing known",
    "[onstep][telescope][snapshot]") {
    Rig rig;
    rig.mount->handshake_only = true;
    rig.connect();
    rig.pause();
    CHECK(rig.driver->get_link_fault().empty());
    std::string message;
    CHECK(error_code_of([&] { (void)rig.driver->get_right_ascension(); }, &message) ==
          alpacacore::AlpacaError::DriverException);
    CHECK(message.find("not available") != std::string::npos);
    CHECK(error_code_of([&] { (void)rig.driver->get_altitude(); }) == alpacacore::AlpacaError::DriverException);
    rig.mount->handshake_only = false;
    REQUIRE(rig.tick(true));  // one good tick fills the frame
    CHECK(rig.driver->get_link_fault().empty());
    CHECK(std::abs(rig.driver->get_right_ascension() - 12.0) < 1e-6);
}

// #1893: with the site unknown, the members that use it refuse as the site getters do, instead of using latitude and
// longitude 0. An Alt/Az slew retries the site read first and sends nothing when it still fails.
TEST_CASE("OnStep snapshot - members that use the site refuse while it is unknown", "[onstep][telescope][snapshot]") {
    Rig rig(/*with_site=*/false);
    rig.mount->garble_site = true;       // the connect cannot read the mount's site
    rig.mount->set_status("nNpEo180#");  // Tracking off, so an Alt/Az slew is not refused for Tracking; no pier side
    rig.connect();
    rig.pause();
    const auto refuses = [](const std::function<void()>& call, const std::string& member) {
        try {
            call();
            FAIL(member + " answered with a site nobody set or read");
        } catch (const alpacacore::AlpacaException& ex) {
            CHECK(ex.error_code() == alpacacore::AlpacaError::InvalidOperation);
            CHECK(std::string(ex.what()).find(member + " needs the site") != std::string::npos);
            CHECK(std::string(ex.what()).find("Invalid OnStep site info response") != std::string::npos);
        }
    };
    refuses([&] { (void)rig.driver->get_side_of_pier(); }, "SideOfPier");
    refuses([&] { (void)rig.driver->get_destination_side_of_pier(1.0, 20.0); }, "DestinationSideOfPier");
    refuses([&] { (void)rig.driver->get_sidereal_time(); }, "SiderealTime");
    CHECK_FALSE(has_entry(*rig.driver, "SideOfPier"));
    CHECK_FALSE(has_entry(*rig.driver, "SiderealTime"));

    // The mount's own pier-side letter needs no site (#2179); only the hour-angle fallback for `o` does.
    rig.mount->set_status("nNpEW180#");
    REQUIRE(rig.tick(false));
    CHECK(rig.driver->get_side_of_pier() == 1);
    rig.mount->set_status("nNpEo180#");
    REQUIRE(rig.tick(false));

    rig.clock.advance(seconds(3));  // past the site retry delay: the slew reads the site again first
    const auto site_reads = rig.mount->count(":Gt");
    refuses([&] { rig.driver->slew_to_alt_az_async(45.0, 180.0); }, "SlewToAltAzAsync");
    CHECK(rig.mount->count(":Gt") == site_reads + 1);
    refuses([&] { rig.driver->slew_to_alt_az(45.0, 180.0); }, "SlewToAltAz");
    CHECK(rig.mount->count(":Sr") == 0);
    CHECK(rig.mount->count(":Sd") == 0);
    CHECK(rig.mount->count(":MS") == 0);

    rig.mount->garble_site = false;  // the poll's full tick reads the site, and the members answer
    rig.clock.advance(seconds(3));
    REQUIRE(rig.tick(true));
    CHECK_NOTHROW((void)rig.driver->get_side_of_pier());
    CHECK_NOTHROW((void)rig.driver->get_sidereal_time());
}

// #1895: a poll that cannot start (no thread) fails the connect, which is undone as a Disconnect is, rather than
// serving the first frame for the whole session.
TEST_CASE("OnStep snapshot - a connect whose status poll cannot start fails and closes the port",
          "[onstep][telescope][snapshot]") {
    Rig rig;
    REQUIRE(rig.server.ok());
    std::atomic<bool> refuse{true};
    onstep::seams_for_testing(*rig.driver).status_poll_spawn.set([&refuse](std::function<void()> body) {
        if (refuse.load()) {
            throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
        }
        return std::thread(std::move(body));
    });
    std::string message;
    try {
        rig.driver->set_connected(true);
    } catch (const alpacacore::AlpacaException& ex) {
        message = ex.what();
    }
    CHECK(message.find("status poll did not start") != std::string::npos);
    CHECK_FALSE(rig.driver->get_connected());
    CHECK(onstep::detail::registered_link_for_testing(rig.info) == nullptr);  // the port was closed
    CHECK(error_code_of([&] { (void)rig.driver->get_right_ascension(); }) == alpacacore::AlpacaError::NotConnected);
    CHECK(rig.clock.waiter_count() == 0);

    refuse = false;  // the next Connect starts the poll
    rig.connect();
    CHECK(rig.clock.wait_for_waiters(1, seconds(2)));
}

// #1895: a Tracking write on a connect whose :GU# read failed reads :GU# first, so the write-through lands in a
// status the getter serves, instead of in a frame with no status until the next good tick.
TEST_CASE("OnStep snapshot - a Tracking write after a connect that read no status is served at once",
          "[onstep][telescope][snapshot]") {
    Rig rig;
    rig.mount->silent_status = true;  // the connect's :GU# times out
    rig.connect();
    rig.pause();
    REQUIRE(error_code_of([&] { (void)rig.driver->get_tracking(); }) == alpacacore::AlpacaError::DriverException);
    rig.mount->silent_status = false;
    rig.driver->set_tracking(false);  // the mount still tracks ("NpEW180#") until the next tick reads it
    CHECK_FALSE(rig.driver->get_tracking());
}

// #1895: Unpark on a connect whose :GU# read failed reads :GU# first, so its write-through lands in a status the
// getter serves; while :GU# stays silent it refuses instead of unparking blind.
TEST_CASE("OnStep snapshot - an Unpark after a connect that read no status is served at once",
          "[onstep][telescope][snapshot]") {
    Rig rig;
    rig.mount->silent_status = true;  // the connect's :GU# times out
    rig.connect();
    rig.pause();
    rig.mount->set_status("nNPEW180#");  // parked, but nothing has read it
    CHECK(error_code_of([&] { rig.driver->unpark(); }) == alpacacore::AlpacaError::DriverException);
    CHECK(rig.mount->count(":hR") == 0);  // nothing was sent while the status was unknown

    rig.mount->silent_status = false;
    rig.driver->unpark();
    CHECK_FALSE(rig.driver->get_at_park());
}

// #1895: an unread status is not taken for "not parked": the commands that check for a park read :GU# first and
// refuse while it does not answer. The stops still go out.
TEST_CASE("OnStep snapshot - a status the connect could not read refuses the commands that check for a park",
          "[onstep][telescope][snapshot]") {
    Rig rig;
    rig.mount->silent_status = true;  // the connect's :GU# times out
    rig.connect();
    rig.pause();
    rig.mount->set_status("nNPEW180#");  // parked, but nothing has read it
    CHECK(error_code_of([&] { rig.driver->pulse_guide(0, 100); }) == alpacacore::AlpacaError::DriverException);
    CHECK(error_code_of([&] { rig.driver->move_axis(0, 1.0); }) == alpacacore::AlpacaError::DriverException);
    CHECK(rig.mount->count(":M") == 0);  // no :Mg, :RA or :Me went out
    CHECK(rig.mount->count(":RA") == 0);
    CHECK_NOTHROW(rig.driver->move_axis(0, 0.0));  // a stop is not held up by the unread status
    CHECK_NOTHROW(rig.driver->abort_slew());

    rig.mount->silent_status = false;  // once :GU# answers, the guard reads it
    CHECK(error_code_of([&] { rig.driver->find_home(); }) == alpacacore::AlpacaError::InvalidWhileParked);
    CHECK(error_code_of([&] { rig.driver->set_tracking(true); }) == alpacacore::AlpacaError::InvalidWhileParked);
}

// Turning tracking off is a stop: an unread status never holds it up, as for AbortSlew and MoveAxis(axis, 0).
TEST_CASE("OnStep snapshot - Tracking off after a connect that read no status still stops tracking",
          "[onstep][telescope][snapshot]") {
    Rig rig;
    rig.mount->silent_status = true;  // the connect's :GU# times out
    rig.connect();
    rig.pause();
    CHECK_NOTHROW(rig.driver->set_tracking(false));  // the :GU# read inside it fails too
    CHECK(rig.mount->count(":ST0") == 1);
}

// ── #2885: the connect reads that fail and the client's own values ────────────────────────────────────────────────

// A connect read that fails leaves its setting at its default and the connect goes on: the product description
// (the name), the coordinate mode (DoesRefraction keeps the local flag) and the pier-side settings.
TEST_CASE("OnStep Telescope Driver - a connect read that fails keeps its default", "[onstep][telescope][unit]") {
    Rig rig(false);
    SECTION(":GVC# gets no reply: the name stays") {
        {
            std::lock_guard<std::mutex> lock(rig.mount->mutex);
            rig.mount->version = "10.24a";
        }
        auto* mount = rig.mount.get();
        rig.mount->set_on_command([mount](const std::string& c) { mount->mute = c == ":GVC#"; });
        connect_paused(rig);
        CHECK(rig.mount->count(":GVC#") == 1);
        CHECK(rig.driver->get_name() == "OnStep Telescope");
    }
    SECTION(":GXEE# answers too much: DoesRefraction is the local flag") {
        {
            std::lock_guard<std::mutex> lock(rig.mount->mutex);
            rig.mount->gxee = std::string(2000, '1');
        }
        connect_paused(rig);
        CHECK_FALSE(rig.driver->get_does_refraction());
        rig.driver->set_does_refraction(true);  // settable: the firmware did not say
        CHECK(rig.driver->get_does_refraction());
    }
    SECTION(":GX96# answers too much: the settings are unknown, with a warning") {
        set_pier(rig, std::string(2000, 'B'));
        LevelCounter logged("Pier-side settings unknown: OnStep response too long");
        connect_paused(rig);
        CHECK(logged.warn() == 1);
        CHECK_FALSE(rig.driver->get_can_set_pier_side());
    }
    CHECK(rig.driver->get_connected());
}

// The client's own values once connected: SlewSettleTime reads back, a SiteLongitude write goes to the mount and
// reads back, and the axis rates answer for the two axes and refuse any other.
TEST_CASE(
    "OnStep Telescope Driver - SlewSettleTime and SiteLongitude read back and the axis rates answer once connected",
    "[onstep][telescope][unit]") {
    Rig rig;
    connect_paused(rig);
    rig.driver->set_slew_settle_time(3);
    CHECK(rig.driver->get_slew_settle_time() == 3);
    rig.driver->set_site_longitude(10.5);
    CHECK(rig.driver->get_site_longitude() == Approx(10.5));
    CHECK(rig.mount->count(":Sg-010*30#") == 1);  // west-positive on the wire
    const auto ranges = rig.driver->get_axis_rate_ranges(0);
    REQUIRE(ranges.size() == 1);
    CHECK(ranges[0].first == 0.0);
    CHECK(ranges[0].second == rig.driver->get_axis_rate_range(1).second);
    CHECK(error_code_of([&] { (void)rig.driver->get_axis_rate_range(3); }) == alpacacore::AlpacaError::InvalidValue);
    CHECK(error_code_of([&] { (void)rig.driver->get_axis_rate_ranges(3); }) == alpacacore::AlpacaError::InvalidValue);
}

TEST_CASE("OnStep Telescope Driver - disconnect clears the firmware reported to device discovery",
          "[onstep][telescope][unit]") {
    Rig rig(false);
    connect_paused(rig);
    REQUIRE(rig.driver->get_device_firmware() == "OnStep 10.23a");
    rig.driver->set_connected(false);
    CHECK_FALSE(rig.driver->get_device_firmware().has_value());
}

// The connect's other steps that may fail: an identity read with no reply leaves the firmware unknown and goes on, a
// longitude the mount refuses leaves the mount's own, and a link lost at the slew-rate preset fails the connect.
TEST_CASE("OnStep Telescope Driver - the connect's identity, longitude and slew-rate steps that fail",
          "[onstep][telescope][unit]") {
    SECTION(":GVP# gets no reply: no firmware, and the connect goes on") {
        Rig rig;
        auto* mount = rig.mount.get();
        rig.mount->set_on_command([mount](const std::string& c) { mount->mute = c == ":GVP#"; });
        connect_paused(rig);
        CHECK_FALSE(rig.driver->get_device_firmware().has_value());
        CHECK(rig.mount->count(":GVN#") == 0);  // the read ended at :GVP#
    }
    SECTION("the configured longitude is refused: the mount's own stands") {
        Rig rig;
        {
            std::lock_guard<std::mutex> lock(rig.mount->mutex);
            rig.mount->sg_reply = "0";
        }
        LevelCounter logged("Site longitude from the device config not written");
        connect_paused(rig);
        CHECK(logged.warn() == 1);
        CHECK(rig.driver->get_site_longitude() == Approx(-74.0));  // :Gg# +074*00, west-positive on the wire
    }
    SECTION("the link drops at the slew-rate preset: the connect fails") {
        Rig rig;
        REQUIRE(rig.server.ok());
        rig.server.hang_up_on(":RS#");  // the server hangs up before the mount sees it
        CHECK(error_code_of([&] { rig.driver->set_connected(true); }) != 0);
        CHECK_FALSE(rig.driver->get_connected());
        CHECK(rig.mount->count(":GC#") == 1);  // the mount clock read just before the preset went out
    }
}

// A connect whose status reads all failed leaves a frame with no status (#1895): a slew then reads :GU# itself, goes
// out once that read answers, and reports a link lost on that read as NotConnected.
TEST_CASE("OnStep Telescope Driver - a slew after a connect that read no status reads :GU# first",
          "[onstep][telescope][unit]") {
    Rig rig;
    rig.mount->handshake_only = true;
    connect_paused(rig);
    rig.mount->handshake_only = false;
    SECTION("the read answers: the GOTO goes out") {
        REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(2.0, 20.0));
        CHECK(rig.mount->count(":MS#") == 1);
    }
    SECTION("the link drops on the read: NotConnected, nothing sent") {
        rig.server.hang_up_on(":GU#");
        CHECK(error_code_of([&] { rig.driver->slew_to_coordinates_async(2.0, 20.0); }) ==
              alpacacore::AlpacaError::NotConnected);
        CHECK(rig.mount->count(":MS#") == 0);
    }
}

// A site read that loses the link is the lost link, not a failed site read: nothing logs it as one (#1754 logs a
// read that failed with the link up).
// Falsified by: ensure_site_info_cached_locked() keeping a NotConnected as a failed read (the WARN would name it).
TEST_CASE("OnStep snapshot - a connect whose site read loses the link logs no failed site read",
          "[onstep][telescope][snapshot]") {
    Rig rig(/*with_site=*/false);
    LevelCounter failed("Could not read the site");
    rig.server.hang_up_on(":Gt#");
    try {
        rig.driver->set_connected(true);
    } catch (const alpacacore::AlpacaException&) {  // NOLINT(bugprone-empty-catch): the link loss fails it
    }
    CHECK(rig.mount->count(":Gt#") == 0);  // hung up on: the read never reached the mount
    CHECK_FALSE(rig.driver->get_connected());
    CHECK(failed.warn() == 0);
}

// A site read that throws something other than an AlpacaException keeps the site unknown and says why.
TEST_CASE("OnStep snapshot - a site read that throws anything else keeps the site unknown",
          "[onstep][telescope][snapshot]") {
    Rig rig(/*with_site=*/false);
    std::function<void()> thrower;
    std::string why;
    SECTION("a std::exception") {
        thrower = [] { throw std::runtime_error("site parse"); };
        why = "(site parse)";
    }
    SECTION("anything else") {
        thrower = [] { throw 7; };
        why = "(unknown error)";
    }
    {
        const ThrowAtLog at("CMD :Gt#", thrower);
        rig.connect();  // its site read throws
        REQUIRE(at.fired());
    }
    rig.pause();
    const auto [code, message] = thrown_by([&] { (void)rig.driver->get_site_latitude(); });
    CHECK(code == alpacacore::AlpacaError::InvalidOperation);
    CHECK(contains(message, why.c_str()));
}

// A mount clock read at connect that throws something other than a std::exception leaves UTCDate refusing, with why.
TEST_CASE("OnStep snapshot - a mount clock read that throws anything else leaves UTCDate unknown",
          "[onstep][telescope][snapshot]") {
    Rig rig;
    {
        const ThrowAtLog at("CMD :GL#", [] { throw 7; });
        rig.connect();
        REQUIRE(at.fired());
    }
    rig.pause();
    const auto [code, message] = thrown_by([&] { (void)rig.driver->get_utc_date(); });
    CHECK(code == alpacacore::AlpacaError::InvalidOperation);
    CHECK(contains(message, "could not be read at connect: unknown error"));
}

// A relink that keeps a park running watches it; a seed status that ends the watch with a failure whose log line
// throws (anything but a lost link) leaves the connect to the link check below it: the connect goes on (#2296).
TEST_CASE("OnStep snapshot - a relink seed whose park verdict throws still connects", "[onstep][telescope][snapshot]") {
    Rig rig;
    connect_paused(rig);
    REQUIRE_NOTHROW(rig.driver->park());  // taken at once: the park is watched
    rig.mount->set_status("nIpEW180#");   // and runs
    REQUIRE(rig.server.drop_connections());
    REQUIRE(alpacacore::test::wait_until([&] { return !rig.driver->get_connected(); }));
    std::atomic<int> reads{0};
    rig.mount->set_on_command([&](const std::string& chunk) {
        if (chunk.rfind(":GU", 0) == 0 && reads.fetch_add(1) == 1) {
            rig.mount->set_status("nNpFEW180#");  // the relink's first read sees it parking, the seed's a failed park
        }
    });
    {
        const ThrowAtLog at("the park failed", [] { throw std::runtime_error("log sink refused"); });
        REQUIRE_NOTHROW(rig.driver->set_connected(true));
        CHECK(at.fired());
    }
    rig.mount->set_on_command(nullptr);
    CHECK(rig.driver->get_connected());
}
