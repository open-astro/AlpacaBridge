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

// OnStep failure paths of the status poll, AbortSlew, park and the end reads: what a read or a stop that fails, or
// throws something unexpected, leaves in the snapshot and in the log (issues #1783, #2885).

#include <alpacacore/telescope_driver.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/vendor/onstep/onstep_telescope_driver.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <functional>
#include <future>
#include <stdexcept>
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
using alpacacore::test::onstep_telescope::connect_paused;
using alpacacore::test::onstep_telescope::connect_rates;
using alpacacore::test::onstep_telescope::contains;
using alpacacore::test::onstep_telescope::elapse;
using alpacacore::test::onstep_telescope::goto_started;
using alpacacore::test::onstep_telescope::LineCount;
using alpacacore::test::onstep_telescope::pause_poll_inside_its_tick;
using alpacacore::test::onstep_telescope::Rig;
using alpacacore::test::onstep_telescope::show;
using alpacacore::test::onstep_telescope::synchronous_slew;
using alpacacore::test::onstep_telescope::ThrowAtLog;
using alpacacore::test::onstep_telescope::tick_until;
using std::chrono::milliseconds;
using std::chrono::seconds;

}  // namespace

// A failed end read keeps the last values served and, a control-path read, feeds no fault latch (#2495): only the
// poll's probes count, so three failed ticks after it latch the fault, not two.
TEST_CASE("OnStep snapshot - a failed end-of-slew read keeps the last values and does not count toward the fault",
          "[onstep][telescope][snapshot]") {
    Rig rig;
    rig.connect();
    rig.pause();
    const double ra = rig.driver->get_right_ascension();
    const double alt = rig.driver->get_altitude();
    rig.mount->garble_position = true;
    REQUIRE_NOTHROW(synchronous_slew(rig, 12.0, 45.0));  // the slew itself ended
    CHECK(rig.driver->get_right_ascension() == ra);
    CHECK(rig.driver->get_altitude() == alt);
    CHECK(rig.driver->get_link_fault().empty());  // the end read counted nothing
    CHECK(rig.tick());                            // the first failed probe
    CHECK(rig.tick());                            // the second
    CHECK(rig.driver->get_link_fault().empty());
    CHECK(rig.tick());  // the third latches
    CHECK_FALSE(rig.driver->get_link_fault().empty());
    rig.mount->garble_position = false;
}

// A failed :GA#/:GZ# read is not a failed tick: the poll keeps the last Alt/Az and the link fault stays clear.
TEST_CASE("OnStep snapshot - a failed Alt/Az read keeps the last value and does not count toward the fault",
          "[onstep][telescope][snapshot]") {
    Rig rig;
    rig.connect();
    rig.pause();
    const double alt = rig.driver->get_altitude();
    REQUIRE(std::abs(alt - 45.0) < 1e-6);
    rig.mount->garble_altaz = true;
    rig.mount->alt_seconds = 36;  // what :GA# would say were it readable
    rig.mount->ra_seconds = 9;    // RA still answers: the new value is served
    // Alt/Az is read on every second tick: three full ticks, so at least the failed reads below happen.
    const auto reads = rig.mount->count(":GA#");
    for (int i = 0; i < 3; ++i) {
        CAPTURE(i);
        REQUIRE(rig.tick(true));
        CHECK(rig.driver->get_link_fault().empty());
    }
    CHECK(rig.mount->count(":GA#") == reads + 3);  // each full tick asked and failed
    CHECK(rig.driver->get_link_fault().empty());
    CHECK(std::abs(rig.driver->get_right_ascension() - (12.0 + 9.0 / 3600.0)) < 1e-6);
    CHECK(rig.driver->get_altitude() == alt);
    rig.mount->garble_altaz = false;
}

// A Park the mount answers "already parked" (:GE# 09) reads :GU# to show it; a link lost on that read is reported as
// for any read, not taken for the no-op.
TEST_CASE("OnStep Telescope Driver - an already-parked answer reports a link lost on the status read after it",
          "[onstep][telescope][unit]") {
    Rig rig;
    connect_paused(rig);
    rig.mount->refuse(":hP", "09#");  // already parked
    auto& server = rig.server;
    rig.mount->set_on_command([&server](const std::string& c) {
        if (c == ":GE#") server.hang_up_on(":GU#");  // the read after the answer meets a hangup
    });
    CHECK(error_code_of([&] { rig.driver->park(); }) == alpacacore::AlpacaError::NotConnected);
    rig.mount->set_on_command({});
    CHECK_FALSE(rig.driver->get_connected());
}

// ── #2885: the poll's and the driver's own failure paths, each reached on purpose ─────────────────────────────────

// A tracking restore after a GOTO that fails for any reason but a lost link is given up and the tick goes on; Slewing
// raises it until the next motion command, and its log line is INFO (#3806).
TEST_CASE("OnStep snapshot - a tracking restore after a GOTO that fails is raised by Slewing and given up",
          "[onstep][telescope][snapshot]") {
    Rig rig;
    goto_started(rig);  // with tracking on: a restore is owed
    const ThrowAtLog at("CMD :Te#", [] { throw std::runtime_error("restore refused"); });
    show(rig, "nNpEW180#");  // the GOTO ended with tracking off: the tick restores it
    CHECK(at.fired());
    CHECK(at.saw("Tracking restore after the GOTO failed: restore refused", alpacacore::logging::LogLevel::Info));
    const auto [code, message] = thrown_by([&] { (void)rig.driver->get_slewing(); });
    CHECK(code == alpacacore::AlpacaError::DriverException);
    CHECK(contains(message, "Tracking restore after the GOTO failed: restore refused"));
    CHECK(rig.driver->get_connected());
    rig.driver->abort_slew();
    CHECK_FALSE(rig.driver->get_slewing());
}

// A tick cancelled while its sample fails gives no verdict: the module counts no failed poll (decision 0006 rule 6).
TEST_CASE("OnStep snapshot - a poll tick cancelled in a sample that fails counts no failed poll",
          "[onstep][telescope][snapshot]") {
    Rig rig;
    rig.connect();
    REQUIRE(rig.clock.wait_for_waiters(1, seconds(2)));
    const LineCount failed(alpacacore::logging::LogLevel::Debug, "State poll failed");
    std::atomic<bool> fired{false};
    std::atomic<bool> seen{false};
    std::future<void> pause;
    rig.mount->set_on_command([&](const std::string& command) {
        if (command.rfind(":GRa", 0) == 0 && !fired.load()) {
            pause = pause_poll_inside_its_tick(*rig.driver, seen);
            rig.mount->garble_position = true;  // and the read the cancel lands in fails
            fired = true;
        }
    });
    REQUIRE(tick_until(rig, fired));
    REQUIRE(seen.load());
    pause.get();
    rig.mount->set_on_command(nullptr);
    rig.mount->garble_position = false;
    CHECK(failed.count() == 0);
}

// A tick whose site read (a full tick, the site still unknown) loses the link ends there: no publish (#1783).
TEST_CASE("OnStep snapshot - a full tick whose site read loses the link ends there", "[onstep][telescope][snapshot]") {
    Rig rig(/*with_site=*/false);
    rig.mount->garble_site = true;  // the site stays unknown, so a full tick reads it again
    connect_paused(rig);
    rig.mount->garble_site = false;
    rig.clock.advance(seconds(3));  // past the site retry delay
    std::atomic<int> published{0};
    onstep::seams_for_testing(*rig.driver).status_poll_after_sample.set([&] { published.fetch_add(1); });
    rig.server.hang_up_on(":Gt#");
    CHECK_FALSE(rig.tick(true));
    onstep::seams_for_testing(*rig.driver).status_poll_after_sample.set(nullptr);
    CHECK(rig.mount->count(":Gt#") == 1);  // the connect's; the tick's never reached the mount
    CHECK(published.load() == 0);
    CHECK_FALSE(rig.driver->get_connected());
}

// A pulse-end measurement whose read fails is logged; IsPulseGuiding still ends at its bound.
TEST_CASE("OnStep snapshot - a pulse-end measurement whose read fails is logged", "[onstep][telescope][snapshot]") {
    Rig rig;
    rig.connect();
    REQUIRE(rig.clock.wait_for_waiters(1, seconds(2)));
    const LineCount logged(alpacacore::logging::LogLevel::Debug, "Pulse-end measurement failed: ");
    const auto waits = rig.clock.wait_count();
    rig.driver->pulse_guide(2, 500);  // East, 0.5 s
    REQUIRE(rig.clock.wait_for_wait_count(waits + 1, seconds(2)));
    rig.mount->silent_status = true;  // the measurement's :GU# times out
    rig.clock.advance(milliseconds(550));
    REQUIRE(rig.clock.wait_for_woken_settled(seconds(5)));
    rig.mount->silent_status = false;
    CHECK(logged.count() == 1);
}

// A pulse-end measurement that cannot start (its slot refused a thread) is logged; the PulseGuide itself went out.
TEST_CASE("OnStep snapshot - a pulse-end measurement that cannot start is logged", "[onstep][telescope][snapshot]") {
    Rig rig;
    rig.connect();
    onstep::seams_for_testing(*rig.driver).pulse_measurement_spawn.set([](std::function<void()>) -> std::thread {
        throw std::runtime_error("no thread");
    });
    const LineCount logged(alpacacore::logging::LogLevel::Info, "Pulse-end measurement did not start: no thread");
    REQUIRE_NOTHROW(rig.driver->pulse_guide(2, 500));
    CHECK(logged.count() == 1);
    CHECK(rig.mount->count(":Mge") == 1);
}

// An AbortSlew stop that throws something other than a std::exception is a failed stop: the others still go out and
// the call reports it.
TEST_CASE("OnStep snapshot - an AbortSlew stop that throws anything else fails the call",
          "[onstep][telescope][snapshot]") {
    Rig rig;
    connect_paused(rig);
    std::pair<int, std::string> refused;
    {
        const ThrowAtLog at("CMD :Q#", [] { throw 7; });
        refused = thrown_by([&] { rig.driver->abort_slew(); });
    }
    CHECK(refused.first == alpacacore::AlpacaError::DriverException);
    CHECK(contains(refused.second, "AbortSlew stop failed: unknown exception"));
    for (const char* stop : {":Qn#", ":Qs#", ":Qe#", ":Qw#"}) {
        CAPTURE(stop);
        CHECK(rig.mount->count(stop) == 1);
    }
}

// AbortSlew's tracking decision reads :GU#; a read that throws something other than an AlpacaException gives the
// restore up, so the GOTO's end gets none.
TEST_CASE("OnStep snapshot - an AbortSlew whose tracking read throws anything else gives the restore up",
          "[onstep][telescope][snapshot]") {
    Rig rig;
    goto_started(rig);  // with tracking on: a restore is owed
    {
        const ThrowAtLog at("CMD :GU#", [] { throw 7; });
        REQUIRE_NOTHROW(rig.driver->abort_slew());
        REQUIRE(at.fired());
    }
    show(rig, "nNpEW180#");  // the GOTO ended with tracking off
    CHECK(rig.mount->count(":Te#") == 0);
}

// AbortSlew of an untracked GOTO reads :GU# to decide on the :ST0# it owes. A latched poll fault, or a read that throws
// anything but a lost link, gives that up too, so a frame that shows tracking after the abort (once a good poll has
// cleared the fault) gets no :ST0#: status unknown, never stop it blind.
// Falsified by: onstep_telescope_driver.cpp:2597 abort_slew() setting `untrack_after_slew_ = true` in its
// AlpacaException catch (the fault section: the next good frame sends :ST0#), or :2603 the same in its catch (...)
// (the other section)
TEST_CASE("OnStep snapshot - an AbortSlew that cannot read the tracking gives the owed tracking stop up",
          "[onstep][telescope][snapshot]") {
    Rig rig;
    connect_rates(rig);
    show(rig, "nNpEW180#");  // Tracking off: the Alt/Az slew owes a :ST0# if its end shows tracking
    rig.driver->slew_to_alt_az_async(40.0, 0.0);
    show(rig, "npEW180#");
    rig.clock.advance(seconds(3));
    SECTION("a latched poll fault") {
        rig.mount->garble_position = true;  // the poll's :GRa# no longer parses: three failed ticks latch the fault
        for (int i = 0; i < 3; ++i) {
            REQUIRE(rig.tick(false));
        }
        REQUIRE_FALSE(rig.driver->get_link_fault().empty());
        CHECK(thrown_by([&] { rig.driver->abort_slew(); }).first == alpacacore::AlpacaError::DriverException);
        rig.mount->garble_position = false;
    }
    SECTION("a status read that throws anything else") {
        const ThrowAtLog at("CMD :GU#", [] { throw 7; });
        REQUIRE_NOTHROW(rig.driver->abort_slew());
        REQUIRE(at.fired());
    }
    rig.mount->clear_log();
    show(rig, "NpEW180#");  // a good frame, and the mount now shows tracking
    REQUIRE(rig.driver->get_link_fault().empty());
    elapse(rig, seconds(1));
    CHECK(rig.mount->count(":ST0#") == 0);
}

// A Park or FindHome ends with tracking off on its own and owes no :ST0#: a frame after it that shows tracking (a hand
// controller turned it on) gets none, whether the mount took the command, or refused the park after its stops.
// Falsified by: onstep_telescope_driver.cpp:3518 finish_park_or_home_locked() setting `untrack_after_slew_ = true`
// (the home section), or :3365 stop_motion_before_park_or_home_locked() setting it (the refused park section)
TEST_CASE("OnStep snapshot - a frame that shows tracking after a Park or FindHome gets no tracking stop",
          "[onstep][telescope][snapshot]") {
    Rig rig;
    connect_rates(rig);
    SECTION("a FindHome the mount took, ended tracking") {
        show(rig, "NpEW180#");
        rig.driver->find_home();
        REQUIRE(rig.mount->count(":hC#") == 1);
        rig.mount->clear_log();
        show(rig, "phEW180#");   // the home GOTO runs
        show(rig, "NpHEo180#");  // at home, tracking
        elapse(rig, seconds(1));
        CHECK(rig.mount->count(":ST0#") == 0);
    }
    SECTION("a Park refused after the stops it sent first") {
        show(rig, "pEW180#");  // a GOTO the mount runs, tracking: the Park stops it first
        rig.mount->set_on_command([&](const std::string& chunk) {
            if (chunk.rfind(":Q", 0) == 0) rig.mount->set_status("NpEW180#");  // stopped at once, still tracking
        });
        rig.mount->refuse(":hP", "02#");  // a refusal that is not "in motion": the body keeps it
        rig.driver->park();
        REQUIRE(alpacacore::test::wait_until(
            [&] { return thrown_by([&] { (void)rig.driver->get_slewing(); }).first != 0; }));
        rig.mount->set_on_command(nullptr);
        REQUIRE(rig.mount->count(":Q#") >= 1);
        rig.mount->clear_log();
        show(rig, "NpEW180#");
        elapse(rig, seconds(1));
        CHECK(rig.mount->count(":ST0#") == 0);
        rig.mount->unscript(":hP");
    }
}

// A synchronous slew that ends with no stop code reads the mount once more to publish its end; a lost link there is
// reported, not swallowed (#1783).
TEST_CASE("OnStep snapshot - a synchronous slew whose end read loses the link reports it",
          "[onstep][telescope][snapshot]") {
    Rig rig;
    connect_rates(rig);
    show(rig, "NpEW180#");
    std::atomic<int> stage{-1};  // -1: the :MS# has not gone out
    rig.mount->set_on_command([&](const std::string& chunk) {
        if (chunk.rfind(":MS", 0) == 0) {
            stage = 0;
        } else if (chunk.rfind(":GU", 0) == 0 && stage.load() == 0) {
            rig.mount->set_status("pEW180#");  // the GOTO runs
            stage = 1;
        } else if (chunk.rfind(":GU", 0) == 0 && stage.load() == 1) {
            rig.mount->set_status("NpEW180#");  // it ends, no stop code
            rig.server.hang_up_on(":GRa#");     // and the controller hangs up on the end read's position
            stage = 2;
        }
    });
    const auto [code, message] = thrown_by([&] { synchronous_slew(rig, 2.0, 20.0); });
    rig.mount->set_on_command(nullptr);
    CHECK(code == alpacacore::AlpacaError::NotConnected);
}
