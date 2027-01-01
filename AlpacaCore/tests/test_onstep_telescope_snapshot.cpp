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

// OnStep getters and DeviceState served from the polled snapshot (decision 0010, OnStep adoption; link-loss policy
// of decision 0009; issue #1783). The driver runs on a FakeTaskClock, so its status poll ticks only when a case
// advances the clock or calls poll_status_now_for_testing(), and the fake mount counts every exchange: a getter
// that asked the mount would show in the count (and pay the injected latency).

#include <alpacacore/telescope_driver.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/link_health.h>
#include <alpacacore/vendor/onstep/onstep_protocol_wrapper.h>
#include <alpacacore/vendor/onstep/onstep_telescope_driver.h>

#include <algorithm>
#include <atomic>
#include <catch2/catch_approx.hpp>
#include <chrono>
#include <cmath>
#include <functional>
#include <future>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "catch2_compat.h"
#include "driver_rig.h"
#include "fake_mount_server.h"
#include "fake_onstep_scripted.h"
#include "fake_task_clock.h"
#include "onstep_telescope_rig.h"

namespace onstep = alpacacore::vendor::onstep;
using Catch::Approx;

namespace {

using alpacacore::test::error_code_of;
using alpacacore::test::FakeTaskClock;
using alpacacore::test::ScriptedOnStep;
using alpacacore::test::onstep_telescope::connect_rates;
using alpacacore::test::onstep_telescope::goto_started;
using alpacacore::test::onstep_telescope::has_entry;
using alpacacore::test::onstep_telescope::kParkedStatus;
using alpacacore::test::onstep_telescope::pause_poll_inside_its_tick;
using alpacacore::test::onstep_telescope::Rig;
using alpacacore::test::onstep_telescope::show;
using alpacacore::test::onstep_telescope::synchronous_slew;
using alpacacore::test::onstep_telescope::tick_until;
using alpacacore::test::onstep_telescope::tracking_onstepx;
using std::chrono::milliseconds;
using std::chrono::seconds;

constexpr auto kLatency = milliseconds(100);

std::chrono::system_clock::time_point time_stamp(const alpacacore::TelescopeDriver& driver) {
    const std::string text = alpacacore::test::time_stamp_of(driver);
    REQUIRE_FALSE(text.empty());
    return alpacacore::test::parse_timestamp(text);
}

}  // namespace

TEST_CASE("OnStep snapshot - getters and DeviceState make no mount exchange at 100 ms per exchange",
          "[onstep][telescope][snapshot]") {
    Rig rig;
    rig.connect();
    REQUIRE(rig.clock.wait_for_waiters(1, seconds(2)));  // the poll is parked: the connect's reads are over
    CHECK(rig.driver->get_declination() == Approx(45.0));
    CHECK(rig.driver->get_azimuth() == Approx(180.0));
    // Past 2 s: a getter that still had a time-to-live would ask the mount from here on. The tick
    // this wakes runs to its end before the count is taken.
    rig.clock.advance(seconds(3));
    REQUIRE(rig.clock.wait_for_woken_settled(seconds(5)));
    REQUIRE(rig.clock.wait_for_waiters(1, seconds(2)));

    rig.mount->latency_ms = static_cast<int>(kLatency.count());
    const int before = rig.mount->exchanges.load();
    const std::vector<std::pair<const char*, std::function<void()>>> reads = {
        {"RightAscension", [&] { (void)rig.driver->get_right_ascension(); }},
        {"Declination", [&] { (void)rig.driver->get_declination(); }},
        {"Altitude", [&] { (void)rig.driver->get_altitude(); }},
        {"Azimuth", [&] { (void)rig.driver->get_azimuth(); }},
        {"Slewing", [&] { (void)rig.driver->get_slewing(); }},
        {"Tracking", [&] { (void)rig.driver->get_tracking(); }},
        {"AtPark", [&] { (void)rig.driver->get_at_park(); }},
        {"AtHome", [&] { (void)rig.driver->get_at_home(); }},
        {"SideOfPier", [&] { (void)rig.driver->get_side_of_pier(); }},
        {"SiteLatitude", [&] { (void)rig.driver->get_site_latitude(); }},
        {"SiderealTime", [&] { (void)rig.driver->get_sidereal_time(); }},
        {"UTCDate", [&] { (void)rig.driver->get_utc_date(); }},
        {"IsPulseGuiding", [&] { (void)rig.driver->get_is_pulse_guiding(); }},
        {"DeviceState", [&] { (void)rig.driver->get_device_state(); }},
    };
    for (const auto& [name, read] : reads) {
        CAPTURE(name);
        read();
    }
    CHECK(rig.mount->exchanges.load() == before);
    // DeviceState drops a getter that throws, so a read that quietly failed would still be fast: name what must
    // be in it.
    for (const char* name :
         {"RightAscension", "Declination", "Altitude", "Azimuth", "Slewing", "Tracking", "SideOfPier", "TimeStamp"}) {
        CAPTURE(name);
        CHECK(has_entry(*rig.driver, name));
    }
    rig.mount->latency_ms = 0;
}

TEST_CASE("OnStep snapshot - a write is read back at once and a poll that sampled before it does not undo it",
          "[onstep][telescope][snapshot]") {
    Rig rig;
    rig.connect();
    rig.pause();
    REQUIRE(rig.driver->get_tracking());

    rig.driver->set_tracking(false);
    CHECK_FALSE(rig.driver->get_tracking());  // read-after-write, with no poll between (the fake still says on)

    // A tick that sampled before a write publishes after it: the write wins.
    rig.driver->set_tracking(true);
    std::atomic<bool> once{false};
    onstep::seams_for_testing(*rig.driver).status_poll_after_sample.set([&] {
        if (!once.exchange(true)) rig.driver->set_tracking(false);
    });
    REQUIRE(rig.tick());  // samples :GU# with tracking on, then the hook writes off
    onstep::seams_for_testing(*rig.driver).status_poll_after_sample.set(nullptr);
    CHECK_FALSE(rig.driver->get_tracking());

    // A sync, written through and read back: the fake mount answers the synced position from :CM# on.
    rig.driver->sync_to_coordinates(3.5, 12.25);
    CHECK(std::abs(rig.driver->get_right_ascension() - 3.5) < 1e-9);
    CHECK(std::abs(rig.driver->get_declination() - 12.25) < 1e-9);
    // A GOTO start reads as Slewing past its grace, though the fake still answers no GOTO, until a tick says so.
    rig.driver->set_tracking(true);
    rig.mount->set_status("NpEW180#");
    rig.driver->slew_to_coordinates_async(12.0, 45.0);
    rig.clock.advance(seconds(3));  // past the 2 s slew grace; the poll is paused, so no tick runs
    CHECK(rig.driver->get_slewing());
    rig.mount->set_position(12.0, 45.0);  // the GOTO has ended at 12h +45
    REQUIRE(rig.tick());
    CHECK_FALSE(rig.driver->get_slewing());
    CHECK(std::abs(rig.driver->get_right_ascension() - 12.0) < 1e-6);  // the mount's own answer again
}

// OnStepX 10.30h answers :GZ# `360*00:00` at home (a DIY controller): the wrapper wraps the azimuth into [0, 360), so
// the connect's read, the poll frame and a read after a slew all say 0.
// Falsified by: get_alt_az() in onstep_protocol_wrapper.cpp passing the parsed azimuth through (Azimuth reads 360).
TEST_CASE("OnStep snapshot - an azimuth of 360 at home reads 0", "[onstep][telescope][snapshot]") {
    Rig rig;
    rig.mount->az_text = "360*00:00#";
    rig.connect();
    rig.pause();
    CHECK(rig.driver->get_azimuth() == 0.0);  // the connect's read
    rig.mount->az_text = "180*00:00#";
    REQUIRE(rig.tick());
    REQUIRE(rig.driver->get_azimuth() == Approx(180.0));
    rig.mount->az_text = "360*00:00#";
    REQUIRE(rig.tick());
    CHECK(rig.driver->get_azimuth() == 0.0);  // the poll frame
    rig.mount->az_text = "359*59:59#";
    REQUIRE(rig.tick());
    CHECK(rig.driver->get_azimuth() == Approx(360.0 - 1.0 / 3600.0).margin(1e-9));  // just under 360 stays
}

TEST_CASE("OnStep snapshot - DeviceState TimeStamp is when the poll measured, not when it was asked",
          "[onstep][telescope][snapshot]") {
    Rig rig;
    rig.connect();
    rig.pause();
    REQUIRE(rig.tick());
    auto age = std::chrono::system_clock::now() - time_stamp(*rig.driver);
    CHECK(age < milliseconds(1000));

    // No tick while the task clock moves 5 s (inside the 30 s bound, no fault): the stamp keeps the frame's age.
    rig.clock.advance(seconds(5));
    REQUIRE(rig.driver->get_connected());
    age = std::chrono::system_clock::now() - time_stamp(*rig.driver);
    CHECK(age > milliseconds(4500));
    CHECK(age < milliseconds(6000));
    // A write-through is not a measurement: the stamp stays.
    rig.driver->set_tracking(false);
    age = std::chrono::system_clock::now() - time_stamp(*rig.driver);
    CHECK(age > milliseconds(4500));
    // The next tick is.
    REQUIRE(rig.tick());
    age = std::chrono::system_clock::now() - time_stamp(*rig.driver);
    CHECK(age < milliseconds(1000));
}

TEST_CASE(
    "OnStep snapshot - a stale frame is served, three failed ticks refuse it, and past the bound the link is "
    "lost",
    "[onstep][telescope][snapshot]") {
    Rig rig(true, 100);  // a muted tick fails after 100 ms, not 300 (#3274)
    rig.mount->hash_acks = true;
    rig.connect();
    rig.pause();
    const double ra = rig.driver->get_right_ascension();

    // Stale is not lost: past kSnapshotMaxAge with no failed tick the frame is still served (decision 0010 rule 6).
    rig.clock.advance(seconds(10));
    CHECK(rig.driver->get_right_ascension() == ra);
    CHECK(rig.driver->get_link_fault().empty());

    rig.mount->mute = true;
    rig.mount->ra_seconds = 30;  // what an answering mount would now say
    CHECK(rig.tick());           // two failed ticks: the frame is still served
    CHECK(rig.tick());
    CHECK(rig.driver->get_right_ascension() == ra);
    CHECK(rig.driver->get_link_fault().empty());
    CHECK(rig.tick());  // the third latches the fault
    CHECK(rig.driver->get_connected());
    CHECK(error_code_of([&] { (void)rig.driver->get_right_ascension(); }) == alpacacore::AlpacaError::DriverException);
    CHECK(error_code_of([&] { (void)rig.driver->get_tracking(); }) == alpacacore::AlpacaError::DriverException);
    CHECK_FALSE(has_entry(*rig.driver, "RightAscension"));

    SECTION("a good tick clears the fault") {
        rig.mount->mute = false;
        CHECK(rig.tick());
        CHECK(rig.driver->get_link_fault().empty());
        CHECK(rig.driver->get_right_ascension() > ra);  // the new measurement
    }
    SECTION("a fault standing past the bound is a lost link") {
        rig.clock.advance(alpacacore::util::kLinkStalenessBound + seconds(1));
        CHECK_FALSE(rig.tick());  // the tick finds the bound and ends the body
        CHECK_FALSE(rig.driver->get_connected());
        CHECK(rig.driver->get_device_state().empty());
        CHECK(error_code_of([&] { (void)rig.driver->get_right_ascension(); }) == alpacacore::AlpacaError::NotConnected);
        rig.mount->mute = false;
        rig.driver->set_connected(true);  // only the client relinks
        CHECK(rig.driver->get_connected());
        CHECK(rig.driver->get_link_fault().empty());
    }
}

TEST_CASE("OnStep snapshot - the poll starts with the connect and ends with the disconnect",
          "[onstep][telescope][snapshot]") {
    Rig rig;
    REQUIRE(rig.server.ok());
    CHECK(rig.clock.waiter_count() == 0);
    rig.driver->set_connected(true);
    REQUIRE(rig.clock.wait_for_waiters(1, seconds(2)));  // the poll body parks for its first tick
    const auto polls = rig.mount->count(":GU#");
    rig.clock.advance(seconds(1));
    REQUIRE(rig.clock.wait_for_woken_settled(seconds(5)));
    CHECK(rig.mount->count(":GU#") == polls + 1);  // one tick

    rig.driver->set_connected(false);
    CHECK(rig.clock.waiter_count() == 0);  // the body was joined
    const int exchanges = rig.mount->exchanges.load();
    rig.clock.advance(seconds(3));
    REQUIRE(rig.clock.wait_for_woken_settled(seconds(5)));  // a live poll would wake and read first
    CHECK(rig.mount->exchanges.load() == exchanges);        // nothing reads the closed link

    rig.driver->set_connected(true);  // a reconnect starts it again
    CHECK(rig.clock.wait_for_waiters(1, seconds(2)));
}

TEST_CASE(
    "OnStep snapshot - the poll restores tracking after a GOTO that ended without it, but not while a Park is "
    "pending",
    "[onstep][telescope][snapshot]") {
    // Declared before the rig: the held Park thread polls it until the rig's teardown joins that thread.
    std::atomic<bool> held{true};
    Rig rig;
    rig.connect();
    rig.pause();
    rig.driver->slew_to_coordinates_async(12.0, 45.0);  // starts with tracking on: a restore is owed
    rig.mount->set_status("nNpEW180#");                 // the GOTO ended with tracking off
    rig.clock.advance(seconds(3));                      // past the slew grace

    SECTION("the tick that reads the end restores it") {
        REQUIRE(rig.tick());
        CHECK(rig.mount->count(":Te#") == 1);
        CHECK(rig.driver->get_tracking());
        REQUIRE(rig.tick());
        CHECK(rig.mount->count(":Te#") == 1);  // once
    }
    SECTION("a Park refused in motion and still retrying gets none") {
        // The park's first try is refused "in motion" (22), so its body is to retry; the spawn seam holds that
        // body, and the tick runs while the Park is pending.
        onstep::seams_for_testing(*rig.driver).park_home_spawn.set([&held](std::function<void()> body) {
            return std::thread([&held, body = std::move(body)] {
                while (held.load()) std::this_thread::sleep_for(milliseconds(1));
                body();
            });
        });
        struct Release {
            std::atomic<bool>& held;
            ~Release() { held = false; }
        } release{held};
        rig.mount->refuse(":hP", "22#");  // mount still in motion
        rig.driver->park();
        REQUIRE(rig.mount->count(":hP#") == 1);
        REQUIRE(rig.driver->get_slewing());  // the Park is pending
        REQUIRE(rig.tick());
        CHECK(rig.mount->count(":Te#") == 0);
        rig.mount->unscript(":hP");
        held = false;
    }
}

// A poll body cancelled while it samples touches neither the link's health nor the mount (decision 0006 rule 6): the
// tick that would send the GOTO's tracking restore, cancelled by a disconnect inside its :GU#, sends none.
TEST_CASE("OnStep snapshot - a poll body cancelled mid-sample sends no tracking restore",
          "[onstep][telescope][snapshot]") {
    // With 20 s reads, a mount that never answers holds the synchronous connect for minutes: the case fails in 60 s
    // instead (#3274). It passes in under a second.
    alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    Rig rig(/*with_site=*/true, /*response_timeout_ms=*/20000);  // the held :GU# must not time out
    rig.connect();
    REQUIRE(rig.clock.wait_for_waiters(1, seconds(2)));  // the poll body parks for its first tick
    rig.driver->slew_to_coordinates_async(12.0, 45.0);   // starts with tracking on: a restore is owed
    rig.mount->set_status("nNpEW180#");                  // the GOTO ended with tracking off
    const auto polls = rig.mount->count(":GU#");
    rig.mount->block_status = true;
    rig.clock.advance(seconds(3));  // past the slew grace: the tick reads the end
    for (int i = 0; i < 2000 && rig.mount->count(":GU#") == polls; ++i) std::this_thread::sleep_for(milliseconds(1));
    REQUIRE(rig.mount->count(":GU#") == polls + 1);  // the tick is inside its :GU#, holding the operation lock
    // Running before the disconnect, so the read below that shows it cancelled is the disconnect's doing (#3274).
    REQUIRE(onstep::status_poll_running_for_testing(*rig.driver));

    auto disconnect = std::async(std::launch::async, [&] { rig.driver->set_connected(false); });
    for (int i = 0; i < 5000 && onstep::status_poll_running_for_testing(*rig.driver); ++i) {
        std::this_thread::sleep_for(milliseconds(1));
    }
    REQUIRE_FALSE(onstep::status_poll_running_for_testing(*rig.driver));  // cancelled, still sampling
    rig.mount->block_status = false;
    REQUIRE(disconnect.wait_for(seconds(20)) == std::future_status::ready);
    disconnect.get();
    CHECK(rig.mount->count(":Te#") == 0);
}

namespace {

// Every :GU# reads a tracking state the last one did not, so every tick has rate offsets to read (rate_watch_of()).
void flip_tracking_on_status(ScriptedOnStep& mount, const std::string& command, std::atomic<bool>& tracking) {
    if (command.rfind(":GU", 0) == 0) {
        tracking = !tracking.load();
        mount.set_status(tracking.load() ? "NpEW180#" : "nNpEW180#");
    }
}

}  // namespace

// A tick cancelled during its site read (a full tick, with the site still unknown) reads no rates after it (decision
// 0006 rule 6), although its :GU# saw a tracking change that reads them (#2942).
TEST_CASE("OnStep snapshot - a poll tick cancelled in its site read reads no rates", "[onstep][telescope][snapshot]") {
    Rig rig(/*with_site=*/false);
    rig.mount->garble_site = true;  // the site stays unknown, so a full tick reads it again
    rig.connect();
    REQUIRE(rig.clock.wait_for_waiters(1, seconds(2)));
    std::atomic<bool> tracking{true};
    std::atomic<bool> fired{false};
    std::atomic<bool> seen{false};
    std::future<void> pause;
    rig.mount->set_on_command([&](const std::string& command) {
        flip_tracking_on_status(*rig.mount, command, tracking);
        if (command.rfind(":Gt", 0) == 0 && !fired.load()) {
            pause = pause_poll_inside_its_tick(*rig.driver, seen);
            fired = true;
        }
    });
    REQUIRE(tick_until(rig, fired));
    REQUIRE(seen.load());
    pause.get();
    rig.mount->set_on_command(nullptr);
    const auto log = rig.mount->commands();
    const auto site_read =
        std::find_if(log.rbegin(), log.rend(), [](const std::string& c) { return c.rfind(":Gt", 0) == 0; });
    REQUIRE(site_read != log.rend());
    CHECK(std::none_of(log.rbegin(), site_read, [](const std::string& c) { return c.rfind(":GXT", 0) == 0; }));
}

// A tick cancelled during its rate reads ends there: it reaches neither the pier-side refresh nor its publish (#2942).
TEST_CASE("OnStep snapshot - a poll tick cancelled in its rate reads ends before its publish",
          "[onstep][telescope][snapshot]") {
    Rig rig;
    rig.connect();
    REQUIRE(rig.clock.wait_for_waiters(1, seconds(2)));
    std::atomic<bool> tracking{true};
    std::atomic<bool> fired{false};
    std::atomic<bool> seen{false};
    std::atomic<int> after_cancel{0};
    std::future<void> pause;
    rig.mount->set_on_command([&](const std::string& command) {
        flip_tracking_on_status(*rig.mount, command, tracking);
        if (command.rfind(":GXTR", 0) == 0 && !fired.load()) {
            pause = pause_poll_inside_its_tick(*rig.driver, seen);
            fired = true;
        }
    });
    onstep::seams_for_testing(*rig.driver).status_poll_after_sample.set([&] {
        if (fired.load()) after_cancel.fetch_add(1);
    });
    REQUIRE(tick_until(rig, fired));
    REQUIRE(seen.load());
    pause.get();
    rig.mount->set_on_command(nullptr);
    onstep::seams_for_testing(*rig.driver).status_poll_after_sample.set(nullptr);
    CHECK(after_cancel.load() == 0);
}

// A tick cancelled between its sample and its publish publishes nothing: the getters keep the frame from before it
// (decision 0006 rule 6, #2942).
TEST_CASE("OnStep snapshot - a poll tick cancelled between its sample and its publish publishes nothing",
          "[onstep][telescope][snapshot]") {
    Rig rig;
    rig.connect();
    REQUIRE(rig.clock.wait_for_waiters(1, seconds(2)));
    const double ra_before = rig.driver->get_right_ascension();
    rig.mount->ra_seconds = 7;  // what the cancelled tick samples
    std::atomic<bool> fired{false};
    std::atomic<bool> seen{false};
    std::future<void> pause;
    onstep::seams_for_testing(*rig.driver).status_poll_after_sample.set([&] {
        if (!fired.load()) {
            pause = pause_poll_inside_its_tick(*rig.driver, seen);
            fired = true;
        }
    });
    REQUIRE(tick_until(rig, fired));
    REQUIRE(seen.load());
    pause.get();
    onstep::seams_for_testing(*rig.driver).status_poll_after_sample.set(nullptr);
    CHECK(rig.driver->get_right_ascension() == Approx(ra_before));
}

// A MoveAxis re-send whose body has left its wait and waits for the operation lock, which a poll tick holds inside its
// :GU#, ends when it gets the lock if the move was cancelled meanwhile (a Slewing read that found the move ended at the
// mount): it re-sends nothing, though the mount would show the move again (#1378, #2942).
TEST_CASE("OnStep snapshot - a re-send cancelled while it waits for the operation lock re-sends nothing",
          "[onstep][telescope][snapshot]") {
    Rig rig;
    rig.connect();
    REQUIRE(rig.clock.wait_for_waiters(1, seconds(2)));  // the poll body
    rig.mount->set_status("NpgEW180#");                  // the mount shows a move ('g')
    rig.driver->move_axis(0, 1.0);                       // the re-send is due in 7 s; the cap waits 60 s
    REQUIRE(rig.clock.wait_for_waiters(3, seconds(2)));
    REQUIRE(rig.mount->count(":Me#") == 1);
    const auto tick_with = [&rig](const std::string& status) {
        rig.mount->set_status(status);
        const auto polls = rig.mount->count(":GU#");
        rig.clock.advance(seconds(1));
        REQUIRE(rig.clock.wait_for_woken_settled(seconds(5)));
        REQUIRE(rig.mount->count(":GU#") == polls + 1);
    };
    tick_with("NpgEW180#");              // a tick sees 'g': the firmware reports the move
    tick_with("NpEW180#");               // the next one publishes the move ended
    rig.mount->set_status("NpgEW180#");  // what the re-send would read if it ran

    const auto polls = rig.mount->count(":GU#");
    rig.mount->block_status = true;
    rig.clock.advance(seconds(1));  // the next tick holds the operation lock inside its :GU#
    REQUIRE(alpacacore::test::wait_until([&] { return rig.mount->count(":GU#") == polls + 1; }, seconds(5)));
    REQUIRE(rig.clock.waiter_count() == 2);  // the re-send and the cap
    rig.clock.advance(seconds(4));           // the re-send is due: its body leaves its wait for the lock
    REQUIRE(alpacacore::test::wait_until([&] { return rig.clock.waiter_count() == 1; }, seconds(5)));
    CHECK_FALSE(rig.driver->get_slewing());  // reads the move ended, which cancels it and its re-send
    rig.mount->block_status = false;
    REQUIRE(rig.clock.wait_for_woken_settled(seconds(5)));
    CHECK(rig.mount->count(":Me#") == 1);
}

TEST_CASE("OnStep snapshot - IsPulseGuiding stays true until a frame sampled after the pulse is published",
          "[onstep][telescope][snapshot]") {
    Rig rig;
    rig.connect();
    REQUIRE(rig.clock.wait_for_waiters(1, seconds(2)));
    const auto waits = rig.clock.wait_count();
    rig.driver->pulse_guide(2, 500);  // East, 0.5 s: the pulse starts its own slot (pulse_measurement_)
    // The status poll body is not touched; the pulse-end body's first wait is the next one counted.
    REQUIRE(rig.clock.wait_for_wait_count(waits + 1, seconds(2)));
    CHECK(rig.driver->get_is_pulse_guiding());
    const auto polls = rig.mount->count(":GRa#");

    // At the pulse's end the frame is still the one from before it.
    rig.clock.advance(milliseconds(500));
    CHECK(rig.driver->get_is_pulse_guiding());
    // 50 ms later the poll measures; then the pulse reads ended.
    rig.mount->ra_seconds = 7;
    rig.clock.advance(milliseconds(50));
    REQUIRE(rig.clock.wait_for_woken_settled(seconds(5)));
    CHECK(rig.mount->count(":GRa#") == polls + 1);
    CHECK_FALSE(rig.driver->get_is_pulse_guiding());
    CHECK(std::abs(rig.driver->get_right_ascension() - (12.0 + 7.0 / 3600.0)) < 1e-6);
}

// #3371: a pulse-end tick that a newer PulseGuide replaced while it waited for the operation lock reads nothing: the
// newer pulse's own tick measures.
// Falsified by: onstep_telescope_driver.cpp poll_tick drop "|| stopped()" from its first check (the replaced tick reads
// the mount once more, in the middle of the newer pulse).
TEST_CASE("OnStep snapshot - a pulse-end tick replaced while it waits for the operation lock reads nothing",
          "[onstep][telescope][snapshot]") {
    alpacacore::test::Latch sending;
    Rig rig;
    const alpacacore::test::ReleaseLatchOnExit release{sending};
    rig.connect();
    REQUIRE(rig.clock.wait_for_waiters(1, seconds(2)));
    rig.driver->pulse_guide(2, 500);  // East, 0.5 s
    REQUIRE(rig.clock.wait_for_waiters(2, seconds(5)));
    rig.mount->set_on_command([&](const std::string& command) {
        if (command.rfind(":Mge", 0) == 0) sending.block();
    });
    auto newer = std::async(std::launch::async, [&] { rig.driver->pulse_guide(2, 3000); });
    REQUIRE(sending.wait_entered());  // the newer pulse holds the operation lock
    const auto polls = rig.mount->count(":GU#");
    rig.clock.advance(milliseconds(550));
    REQUIRE(alpacacore::test::wait_until([&] { return rig.clock.waiter_count() == 1; }));  // the tick left its wait
    sending.release();
    REQUIRE_NOTHROW(newer.get());
    REQUIRE(rig.clock.wait_for_woken_settled(seconds(5)));
    CHECK(rig.mount->count(":GU#") == polls);
    CHECK(rig.driver->get_is_pulse_guiding());
    rig.mount->set_on_command(nullptr);
}

// #3371: a pulse-end tick stopped while it samples, as a Disconnect stops it, publishes nothing: the getters keep the
// frame from before it.
// Falsified by: onstep_telescope_driver.cpp start_pulse_measurement pass a `stopped` that is always false to poll_tick
// (the stopped tick publishes the position it read).
TEST_CASE("OnStep snapshot - a pulse-end tick stopped during its sample publishes nothing",
          "[onstep][telescope][snapshot]") {
    Rig rig;
    rig.connect();
    REQUIRE(rig.clock.wait_for_waiters(1, seconds(2)));
    const double ra_before = rig.driver->get_right_ascension();
    rig.driver->pulse_guide(2, 500);  // East, 0.5 s
    REQUIRE(rig.clock.wait_for_waiters(2, seconds(5)));
    rig.mount->ra_seconds = 7;  // what the stopped tick samples
    std::future<void> pause;
    std::atomic<bool> stopped{false};
    rig.mount->set_on_command([&](const std::string& command) {
        if (command.rfind(":GDe", 0) != 0 || stopped.load()) return;
        const bool was_live = onstep::pulse_measurement_live_for_testing(*rig.driver);
        pause = std::async(std::launch::async, [&] { onstep::set_status_poll_paused_for_testing(*rig.driver, true); });
        stopped = was_live && alpacacore::test::wait_until(
                                  [&] { return !onstep::pulse_measurement_live_for_testing(*rig.driver); }, seconds(5));
    });
    rig.clock.advance(milliseconds(550));
    REQUIRE(rig.clock.wait_for_woken_settled(seconds(10)));
    REQUIRE(stopped.load());
    pause.get();
    rig.mount->set_on_command(nullptr);
    CHECK(rig.driver->get_right_ascension() == Approx(ra_before));
}

// The 1 s ticks run on through a pulse guide; one extra tick 50 ms after its end ends the IsPulseGuiding hold.
TEST_CASE("OnStep snapshot - a pulse guide keeps the poll's 1 s ticks and adds one at the pulse's end",
          "[onstep][telescope][snapshot]") {
    Rig rig;
    rig.connect();
    REQUIRE(rig.clock.wait_for_waiters(1, seconds(2)));  // the poll waits for its first tick, 1 s away
    const auto waits = rig.clock.wait_count();
    rig.driver->pulse_guide(0, 3000);                               // North, 3 s
    REQUIRE(rig.clock.wait_for_wait_count(waits + 1, seconds(2)));  // the pulse-end tick waits too

    for (int second = 1; second <= 3; ++second) {
        CAPTURE(second);
        const auto polls = rig.mount->count(":GU#");
        rig.clock.advance(seconds(1));
        REQUIRE(rig.clock.wait_for_woken_settled(seconds(5)));
        CHECK(rig.mount->count(":GU#") == polls + 1);  // a regular tick every second, the pulse's end included
        CHECK(rig.driver->get_is_pulse_guiding());     // the tick at the end sampled before end + 50 ms
    }
    const auto polls = rig.mount->count(":GU#");
    rig.clock.advance(milliseconds(50));
    REQUIRE(rig.clock.wait_for_woken_settled(seconds(5)));
    CHECK(rig.mount->count(":GU#") == polls + 1);  // the pulse-end tick
    CHECK_FALSE(rig.driver->get_is_pulse_guiding());
}

// The synchronous slew publishes where it ended (decision 0010): read right after it returns, with no poll
// tick between, the getters serve the slew's end, not the frame from before it.
TEST_CASE("OnStep snapshot - a synchronous slew publishes the position where it ended",
          "[onstep][telescope][snapshot]") {
    Rig rig;
    rig.connect();
    rig.pause();
    REQUIRE(std::abs(rig.driver->get_right_ascension() - 12.0) < 1e-9);
    rig.mount->ra_seconds = 33;  // where the GOTO ends
    const auto polls = rig.mount->count(":GRa#");
    synchronous_slew(rig, 12.0, 45.0);
    CHECK(rig.mount->count(":GRa#") == polls + 1);  // the slew's own end read; the poll is paused
    CHECK(std::abs(rig.driver->get_right_ascension() - (12.0 + 33.0 / 3600.0)) < 1e-6);
    CHECK(std::abs(rig.driver->get_declination() - 45.0) < 1e-6);
    CHECK(std::abs(rig.driver->get_altitude() - 45.0) < 1e-6);
    CHECK(std::abs(rig.driver->get_azimuth() - 180.0) < 1e-6);
    CHECK_FALSE(rig.driver->get_slewing());
}

// A control path's :GU# read writes through only a status that differs from the frame's: an equal one leaves
// the poll sample in flight to publish, a different one drops it (decision 0010 point 4).
TEST_CASE("OnStep snapshot - a control-path status read drops the poll sample in flight only when it differs",
          "[onstep][telescope][snapshot]") {
    Rig rig;
    rig.mount->set_status("nNPEW180#");  // parked: Park() reads :GU# and returns, a no-op
    rig.connect();
    rig.pause();
    const double ra = rig.driver->get_right_ascension();
    rig.mount->ra_seconds = 10;  // what the tick samples
    std::string during;          // the :GU# Park() reads inside the tick's window
    onstep::seams_for_testing(*rig.driver).status_poll_after_sample.set([&] {
        rig.mount->set_status(during);
        rig.driver->park();
    });

    SECTION("an equal status") {
        during = "nNPEW180#";
        REQUIRE(rig.tick());
        CHECK(std::abs(rig.driver->get_right_ascension() - (12.0 + 10.0 / 3600.0)) < 1e-6);  // published
    }
    SECTION("a different status") {
        during = "NPEW180#";  // still parked, now tracking
        REQUIRE(rig.tick());
        CHECK(rig.driver->get_right_ascension() == ra);  // the tick was dropped
        CHECK(rig.driver->get_tracking());               // the read was written through
    }
    onstep::seams_for_testing(*rig.driver).status_poll_after_sample.set(nullptr);
}

// The regular tick and the pulse-end tick both publish after they release the operation lock. A tick whose sample
// is older than the held frame's is skipped, so a stalled older tick cannot land its frame on top of a newer one.
TEST_CASE("OnStep snapshot - a tick's publish drops an older tick that is still between its sample and its publish",
          "[onstep][telescope][snapshot]") {
    Rig rig;
    rig.connect();
    rig.pause();
    rig.mount->ra_seconds = 10;  // what tick A samples
    std::atomic<bool> once{false};
    bool b_published = false;
    onstep::seams_for_testing(*rig.driver).status_poll_after_sample.set([&] {
        if (once.exchange(true)) {
            return;  // tick B's own after-sample call
        }
        rig.mount->ra_seconds = 20;  // what tick B samples
        b_published = rig.tick();    // B samples and publishes inside A's gap
    });
    REQUIRE(rig.tick());  // A: samples 10, then B publishes 20, then A's publish is dropped
    onstep::seams_for_testing(*rig.driver).status_poll_after_sample.set(nullptr);
    REQUIRE(b_published);
    CHECK(std::abs(rig.driver->get_right_ascension() - (12.0 + 20.0 / 3600.0)) < 1e-6);
}

// A pulse-end body of an earlier pulse that takes the operation lock in the gap between a newer PulseGuide's
// unlock and its start() has not been replaced yet (decision 0006 rule 6): the newer pulse supersedes it under the
// lock, so the body's own check sees it and it samples nothing and publishes no frame (so it sends no tracking
// restore either). Since #2504 a PulseGuide is refused while a GOTO runs, so no restore is owed while a pulse is
// accepted, and the case no longer starts one.
TEST_CASE("OnStep snapshot - a pulse-end body superseded by a newer PulseGuide samples and publishes nothing",
          "[onstep][telescope][snapshot]") {
    Rig rig;
    rig.connect();
    REQUIRE(rig.clock.wait_for_waiters(1, seconds(2)));
    const auto waits = rig.clock.wait_count();
    rig.driver->pulse_guide(2, 500);  // the old pulse-end body waits 550 ms
    REQUIRE(rig.clock.wait_for_wait_count(waits + 1, seconds(2)));
    rig.mount->ra_seconds = 9;  // what a published frame would show
    const auto reads = rig.mount->count(":GU#");
    bool body_returned = false;
    onstep::seams_for_testing(*rig.driver).pulse_guide_gap.set([&] {
        // The newer pulse has unlocked and not yet started: the old body wakes now and takes the operation lock.
        rig.clock.advance(milliseconds(550));
        (void)rig.clock.wait_for_woken_settled(seconds(5));
        for (int i = 0; i < 5000 && onstep::pulse_measurement_running_for_testing(*rig.driver); ++i) {
            std::this_thread::sleep_for(milliseconds(1));  // real time for the body to return, not a driver timer
        }
        body_returned = !onstep::pulse_measurement_running_for_testing(*rig.driver);
    });
    rig.driver->pulse_guide(3, 500);  // the newer pulse supersedes it
    onstep::seams_for_testing(*rig.driver).pulse_guide_gap.set(nullptr);
    REQUIRE(body_returned);
    CHECK(rig.mount->count(":GU#") == reads);                          // it did not even sample
    CHECK(std::abs(rig.driver->get_right_ascension() - 12.0) < 1e-6);  // its frame is not published
}

// A Disconnect that lands between a PulseGuide's unlock and its start() has already joined the pulse-end slot, so
// the body that start() then installs belongs to the old session. The next Connect joins it before the new
// session starts, so it neither waits on into the new session nor samples or publishes there.
TEST_CASE("OnStep snapshot - a reconnect joins a pulse-end body started after the disconnect's join",
          "[onstep][telescope][snapshot]") {
    Rig rig;
    rig.connect();
    REQUIRE(rig.clock.wait_for_waiters(1, seconds(2)));  // the status poll
    onstep::seams_for_testing(*rig.driver).pulse_guide_gap.set([&] { rig.driver->set_connected(false); });
    rig.driver->pulse_guide(2, 500);  // unlocks, the Disconnect runs, then the pulse-end body starts
    onstep::seams_for_testing(*rig.driver).pulse_guide_gap.set(nullptr);
    REQUIRE_FALSE(rig.driver->get_connected());
    REQUIRE(onstep::pulse_measurement_running_for_testing(*rig.driver));  // waiting its 550 ms
    REQUIRE(rig.clock.wait_for_waiters(1, seconds(2)));
    CHECK(rig.clock.waiter_count() == 1);  // only that body: the poll was joined

    rig.driver->set_connected(true);
    REQUIRE(rig.driver->get_connected());
    CHECK_FALSE(onstep::pulse_measurement_running_for_testing(*rig.driver));  // joined by the connect
    REQUIRE(rig.clock.wait_for_waiters(1, seconds(2)));                       // the new session's poll
    CHECK(rig.clock.waiter_count() == 1);                                     // and nothing else
}

// #2257: on a parked mount a bad MoveAxis axis or rate is InvalidValue, not InvalidWhileParked; a good one is still
// refused as parked.
TEST_CASE("OnStep snapshot - a parked mount answers InvalidValue to a bad MoveAxis argument",
          "[onstep][telescope][snapshot]") {
    Rig rig;
    rig.mount->set_status("nNPEW180#");  // parked
    rig.connect();
    REQUIRE(rig.driver->get_at_park());
    CHECK(error_code_of([&] { rig.driver->move_axis(5, 0.1); }) == alpacacore::AlpacaError::InvalidValue);
    CHECK(error_code_of([&] { rig.driver->move_axis(0, std::numeric_limits<double>::quiet_NaN()); }) ==
          alpacacore::AlpacaError::InvalidValue);
    CHECK(error_code_of([&] { rig.driver->move_axis(0, 1.0); }) == alpacacore::AlpacaError::InvalidWhileParked);
}

// #3371: the tracking restore a GOTO owes is not sent while an axis jogs (a 4.x mount refuses it mid-move), and goes
// out once the jog ended. Falsified by: onstep_telescope_driver.cpp finish_slew_if_ended_locked drop the
// manual_axis_slewing_ checks (:Te# goes out during the jog).
TEST_CASE("OnStep snapshot - a tracking restore waits until a MoveAxis that followed the GOTO ends",
          "[onstep][telescope][snapshot]") {
    const int axis = GENERATE(0, 1);
    CAPTURE(axis);
    Rig rig;
    goto_started(rig);
    rig.mount->set_position(2.0, 20.0);   // on the target
    rig.mount->set_status("nNpgEW180#");  // the GOTO ended with tracking off, and the axis jogs
    rig.driver->move_axis(axis, 1.0);
    REQUIRE(rig.tick(false));
    CHECK(rig.mount->count(":Te#") == 0);
    rig.driver->move_axis(axis, 0.0);
    show(rig, "nNpEW180#");
    CHECK(rig.mount->count(":Te#") == 1);
}

// OnStepX's :hR# restores the park with tracking on (Park.cpp Park::restore(true) -> mount.tracking(true)), so an
// Unpark the mount took (a `1`, or a `0` with :GE# 00 or 25) reads Tracking true at once; the poll's next frame is not
// waited for. "Not parked" (:GE# 11) unparks nothing, and OnStep 4.x has no source here to check, so both keep the
// frame's Tracking until the next poll.
// Falsified by: unpark() not writing is_tracking through (a); not writing it for a `0` reply with :GE# code 00 or 25
// (taken as accepted: the second section); writing it for code 11 (b) or for OnStep 4.x (c).
TEST_CASE("OnStep Unpark - Tracking reads true at once on OnStepX", "[onstep][telescope][snapshot]") {
    Rig rig;
    SECTION("OnStepX accepts :hR#") {
        connect_rates(rig);
        show(rig, "nNPEW180#");  // parked, tracking off
        REQUIRE_FALSE(rig.driver->get_tracking());
        rig.driver->unpark();
        CHECK(rig.mount->count(":hR#") == 1);
        CHECK(rig.driver->get_tracking());
        CHECK_FALSE(rig.driver->get_at_park());
    }
    SECTION("OnStepX answers 0 and :GE# says 00 or 25 (taken as accepted): Tracking reads true") {
        const char* const ge = GENERATE("00#", "25#");
        connect_rates(rig);
        show(rig, "nNPEW180#");  // parked, tracking off
        rig.mount->refuse(":hR", ge);
        REQUIRE_NOTHROW(rig.driver->unpark());
        CHECK(rig.mount->count(":hR#") == 1);
        CHECK(rig.driver->get_tracking());
        CHECK_FALSE(rig.driver->get_at_park());
    }
    SECTION("OnStepX answers 'not parked' (code 11): Tracking keeps the frame's value") {
        connect_rates(rig);
        show(rig, "nNpEW180#");  // not parked, tracking off
        rig.mount->refuse(":hR", "11#");
        CHECK_NOTHROW(rig.driver->unpark());
        CHECK(rig.mount->count(":hR#") == 1);
        CHECK_FALSE(rig.driver->get_tracking());
        CHECK_FALSE(rig.driver->get_at_park());
    }
    SECTION("OnStep 4.x accepts :hR#: Tracking keeps the frame's value") {
        connect_rates(rig, "4.24s");
        show(rig, "nNPEW180#");
        rig.driver->unpark();
        CHECK(rig.mount->count(":hR#") == 1);
        CHECK_FALSE(rig.driver->get_tracking());
        CHECK_FALSE(rig.driver->get_at_park());
    }
}

namespace {

// #2495: the rig's scripted OnStepX behind its loopback server, for alpacacore::test::PolledRig.
struct PolledOnStep {
    std::shared_ptr<ScriptedOnStep> mount = tracking_onstepx();
    alpacacore::test::FakeMountServer server{alpacacore::test::onstep_responder(mount)};
};

// The OnStep telescope on the PolledRig: 1 s poll, a site in the config, replies bounded at `response_timeout_ms`.
struct OnStepPolledRig : alpacacore::test::PolledRig<PolledOnStep, alpacacore::TelescopeDriver> {
    explicit OnStepPolledRig(int response_timeout_ms = 300)
        : PolledRig({seconds(1), milliseconds(2000)}, [response_timeout_ms](PolledOnStep& fake, FakeTaskClock& clock) {
              REQUIRE(fake.server.ok());
              fake.mount->clock = &clock;
              onstep::ConnectionInfo info;
              info.type = onstep::ConnectionType::Network;
              info.host = "127.0.0.1";
              info.tcp_port = fake.server.port();
              info.response_timeout_ms = response_timeout_ms;
              return onstep::create_onstep_telescope_with_site(0, info, -33.856784, 151.215297, std::nullopt, false,
                                                               clock);
          }) {}
    ~OnStepPolledRig() {
        fake().mount->mute = false;
        fake().mount->latency_ms = 0;
    }
    OnStepPolledRig(const OnStepPolledRig&) = delete;
    OnStepPolledRig& operator=(const OnStepPolledRig&) = delete;
};

}  // namespace

// #2495: a getter answers from the frame while a tick waits for a reply; three failed probes latch
// the fault (Connected stays true); a frame that no probe has refreshed for util::kLinkStalenessBound is a lost link,
// on the tick that finds it and not one tick later.
TEST_CASE("OnStep PolledState - getters answer during a slow tick, three failed probes latch, the bound loses the link",
          "[onstep][telescope][snapshot][polledstate]") {
    {
        // The mount holds the tick's first reply until the getters have answered. A getter that waits for the tick
        // can answer only after the release, so this does not depend on the speed of the host.
        OnStepPolledRig rig(30000);
        rig.fake().mount->hash_acks = true;
        REQUIRE(rig.connect());
        auto& mount = *rig.fake().mount;
        const auto reply = std::make_shared<alpacacore::test::Latch>();
        mount.set_on_command([reply](const std::string&) { reply->block(); });
        std::future<void> ra;
        std::future<void> state;
        {
            const alpacacore::test::ReleaseLatchOnExit release{*reply};
            rig.clock().advance(seconds(1));
            REQUIRE(reply->wait_entered());  // the tick is inside its first exchange
            ra = std::async(std::launch::async, [&] { (void)rig.driver().get_right_ascension(); });
            state = std::async(std::launch::async, [&] { (void)rig.driver().get_device_state(); });
            CHECK(ra.wait_for(seconds(5)) == std::future_status::ready);
            CHECK(state.wait_for(seconds(5)) == std::future_status::ready);
        }
        CHECK_NOTHROW(ra.get());
        CHECK_NOTHROW(state.get());
        REQUIRE(rig.clock().wait_for_woken_settled(seconds(5)));
    }

    OnStepPolledRig rig;
    rig.fake().mount->hash_acks = true;
    REQUIRE(rig.connect());
    auto& mount = *rig.fake().mount;
    rig.tick();
    const auto published_at = rig.clock().now();  // the last good frame
    const double ra = rig.driver().get_right_ascension();

    mount.mute = true;
    rig.tick(2);  // two failed probes: the frame is still served
    CHECK(rig.driver().get_right_ascension() == ra);
    CHECK(rig.driver().get_link_fault().empty());
    rig.tick();  // the third latches the fault
    CHECK(rig.driver().get_connected());
    CHECK(error_code_of([&] { (void)rig.driver().get_right_ascension(); }) == alpacacore::AlpacaError::DriverException);
    CHECK_FALSE(rig.driver().get_link_fault().empty());

    // One period short of the bound: still faulted, not lost.
    rig.clock().advance(published_at + alpacacore::util::kLinkStalenessBound - seconds(1) - rig.clock().now());
    REQUIRE(rig.clock().wait_for_woken_settled(seconds(5)));
    REQUIRE(rig.clock().wait_for_waiters(1, seconds(2)));
    CHECK(rig.driver().get_connected());
    CHECK(error_code_of([&] { (void)rig.driver().get_right_ascension(); }) == alpacacore::AlpacaError::DriverException);

    rig.clock().advance(seconds(1));  // the frame is now kLinkStalenessBound old: this tick loses the link
    REQUIRE(rig.clock().wait_for_woken_settled(seconds(5)));
    CHECK_FALSE(rig.driver().get_connected());
    CHECK(error_code_of([&] { (void)rig.driver().get_right_ascension(); }) == alpacacore::AlpacaError::NotConnected);
    CHECK(rig.driver().get_link_fault().find("lost") != std::string::npos);
}

// The tick that first shows a motion ended reads Alt/Az itself: the Alt/Az read stays on every second tick, and a
// non-full tick that copied them from a mid-motion frame served "not slewing" beside a position from before the stop
// (seen on a DIY OnStepX controller, 2026-12-20: 45.130/89.913, then 45.169/90.142 half a second later, mount still).
// Falsified by: sample_locked() reading :GA#/:GZ# only with `full` (the end frame reports the mid-motion 45/90).
TEST_CASE("OnStep snapshot - the frame that shows a motion ended carries the Alt/Az read after the stop",
          "[onstep][telescope][snapshot][altaz-end]") {
    const auto [moving, ended] = GENERATE(std::pair<const char*, const char*>{"pEW180#", "NpEW180#"},       // a GOTO
                                          std::pair<const char*, const char*>{"NIpEW180#", kParkedStatus},  // a park
                                          std::pair<const char*, const char*>{"NgpEW180#", "NpEW180#"},   // a MoveAxis
                                          std::pair<const char*, const char*>{"NhpEW180#", "NpEW180#"});  // a home
    INFO(moving << " -> " << ended);
    Rig rig;
    rig.connect();
    rig.pause();
    rig.mount->set_alt_az("+45*00#", "090*00#");
    show(rig, moving, true);  // a full tick: the mid-motion Alt/Az
    CHECK(rig.driver->get_altitude() == Approx(45.0).margin(1e-6));

    rig.mount->set_alt_az("+46*30#", "091*00#");  // the mount stopped a little further on
    show(rig, ended, false);                      // a non-full tick shows the end
    CHECK_FALSE(rig.driver->get_slewing());
    CHECK(rig.driver->get_altitude() == Approx(46.5).margin(1e-6));
    CHECK(rig.driver->get_azimuth() == Approx(91.0).margin(1e-6));

    // A tick at rest and not full keeps the frame's Alt/Az: the cadence is unchanged.
    rig.mount->set_alt_az("+10*00#", "010*00#");
    show(rig, ended, false);
    CHECK(rig.driver->get_altitude() == Approx(46.5).margin(1e-6));
}

// A control path's :GU# can see the motion end before the poll does: it writes the stopped status into the held frame
// beside the mid-motion Alt/Az, and the next non-full tick, finding the frame already stopped, would not read them.
// The write marks the frame (PolledFrame::altaz_owed) and the next tick reads Alt/Az once. AbortSlew's refresh of a
// GOTO that owes a tracking restore is the control path here.
// Falsified by: sample_locked() without `previous.altaz_owed ||` in altaz_due (the tick after the abort serves 45/90).
TEST_CASE("OnStep snapshot - a motion end a control path read first still gets the Alt/Az read on the next tick",
          "[onstep][telescope][snapshot][altaz-end]") {
    Rig rig;
    rig.connect();
    rig.pause();
    rig.mount->set_alt_az("+45*00#", "090*00#");
    rig.driver->slew_to_coordinates_async(12.0, 45.0);  // tracking was on: AbortSlew reads :GU# to judge the restore
    show(rig, "pEW180#", true);                         // a full tick: the mid-motion Alt/Az
    CHECK(rig.driver->get_altitude() == Approx(45.0).margin(1e-6));

    rig.mount->set_alt_az("+46*30#", "091*00#");  // the mount stopped a little further on
    rig.mount->set_status("NpEW180#");
    rig.driver->abort_slew();  // its :GU# shows the end first and writes it through
    CHECK_FALSE(rig.driver->get_slewing());

    rig.mount->clear_log();
    REQUIRE(rig.tick(false));  // the frame is already stopped: only the owed flag brings the read
    CHECK(rig.driver->get_altitude() == Approx(46.5).margin(1e-6));
    CHECK(rig.driver->get_azimuth() == Approx(91.0).margin(1e-6));
    CHECK(rig.mount->count(":GA#") == 1);

    // Paid once: a tick at rest and not full keeps the frame's Alt/Az and asks for none.
    rig.mount->set_alt_az("+10*00#", "010*00#");
    rig.mount->clear_log();
    REQUIRE(rig.tick(false));
    CHECK(rig.driver->get_altitude() == Approx(46.5).margin(1e-6));
    CHECK(rig.mount->count(":GA#") == 0);
}

// A control path's write-through can end a motion too: a Park the mount answers "already parked" (:GE# 09) writes
// parked and not slewing into a frame that showed a GOTO, and the status it then reads equals the frame's and is not
// written, so only write_status_locked() can owe the Alt/Az read.
// Falsified by: write_status_locked() without `frame.altaz_owed = true` (the tick after the Park serves 45/90).
TEST_CASE("OnStep snapshot - a write-through that ends a motion still gets the Alt/Az read on the next tick",
          "[onstep][telescope][snapshot][altaz-end]") {
    Rig rig;
    rig.connect();
    rig.pause();
    rig.mount->set_alt_az("+45*00#", "090*00#");
    show(rig, "pEW180#", true);  // a full tick: a GOTO, the mid-motion Alt/Az
    CHECK(rig.driver->get_altitude() == Approx(45.0).margin(1e-6));

    // The mount keeps showing the GOTO through the Park's stop-settle wait; it stops, parked, as it takes the
    // body's :hP# and answers 09.
    auto& mount = *rig.mount;
    std::atomic<bool> answered{false};
    mount.refuse(":hP", "09#");  // already parked
    mount.set_on_command([&mount, &answered](const std::string& command) {
        if (command == ":hP#") {
            mount.set_alt_az("+46*30#", "091*00#");
            mount.set_status(kParkedStatus);
            answered = true;
        }
    });
    rig.driver->park();
    const auto give_up = std::chrono::steady_clock::now() + seconds(20);
    while (!answered.load() && std::chrono::steady_clock::now() < give_up) {
        if (rig.clock.wait_for_waiters(1, milliseconds(50))) {
            rig.clock.advance(milliseconds(100));
            (void)rig.clock.wait_for_woken_settled(seconds(5));
        }
    }
    REQUIRE(answered.load());
    mount.set_on_command({});
    const auto parked_by = std::chrono::steady_clock::now() + seconds(5);
    while (rig.driver->get_slewing() && std::chrono::steady_clock::now() < parked_by) {
        std::this_thread::sleep_for(milliseconds(1));  // the body writes the stop after the mount's answer
    }
    CHECK_FALSE(rig.driver->get_slewing());

    rig.mount->clear_log();
    REQUIRE(rig.tick(false));  // the frame is already stopped: only the owed flag brings the read
    CHECK(rig.driver->get_altitude() == Approx(46.5).margin(1e-6));
    CHECK(rig.driver->get_azimuth() == Approx(91.0).margin(1e-6));
    CHECK(rig.mount->count(":GA#") == 1);

    rig.mount->set_alt_az("+10*00#", "010*00#");
    rig.mount->clear_log();
    REQUIRE(rig.tick(false));
    CHECK(rig.driver->get_altitude() == Approx(46.5).margin(1e-6));
    CHECK(rig.mount->count(":GA#") == 0);
}
