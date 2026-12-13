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

// Rainbow Astro host clock trust at connect and the host clock re-sync (open-astro#2419, #2480): the connect writes the
// host clock into the mount (:SG, :SC, :SL) only while util::HostClockTrust::trusted(), and on_host_clock_changed()
// re-syncs it later, off the timer thread, never under driver motion, never over a client's UTCDate write
// (ascom-contract.instructions.md, the mount clock rule). Also the mount clock read across local midnight. The Rig
// (rainbowastro_rig.h) starts untrusted; a case that needs trust turns the kernel probe on, and the Rig's guard
// restores it.

#include <alpacacore/alpaca_errors.h>
#include <alpacacore/telescope_driver.h>
#include <alpacacore/util/client_utc_warning.h>
#include <alpacacore/util/host_clock_trust.h>
#include <alpacacore/vendor/rainbowastro/rainbowastro_telescope_driver.h>

#include <atomic>
#include <chrono>
#include <stdexcept>
#include <string>
#include <thread>

#include "catch2_compat.h"
#include "driver_rig.h"
#include "fake_rainbowastro_mount.h"
#include "fake_task_clock.h"
#include "rainbowastro_rig.h"

namespace {

using alpacacore::TelescopeDriver;
using alpacacore::test::wait_until;
using alpacacore::test::rainbowastro_rig::Rig;
namespace rainbow = alpacacore::vendor::rainbowastro;
using namespace std::chrono_literals;

const alpacacore::util::HostClockEvent kStepped{alpacacore::util::HostClockEvent::Kind::Stepped,
                                                std::chrono::milliseconds(24507000)};
const alpacacore::util::HostClockEvent kBecameTrusted{alpacacore::util::HostClockEvent::Kind::BecameTrusted,
                                                      std::chrono::milliseconds(0)};

bool near_host_now(std::chrono::system_clock::time_point utc) {
    const auto diff = utc - std::chrono::system_clock::now();
    return diff < 5s && diff > -5s;
}

void trust_host_clock() {
    alpacacore::util::ClientUtcWarning::set_host_synchronized_probe([] { return true; });
}

bool resync_done(TelescopeDriver& d) {
    return wait_until([&] { return !rainbow::clock_resync_running_for_testing(d); });
}

}  // namespace

// Falsified by: rainbowastro_telescope_driver.cpp read_mount_clock_locked() writing nothing on a trusted host clock,
// or write_mount_clock_locked() sending :SG+10# for GMT+10 (the wire sign is inverted).
TEST_CASE("Rainbow Astro host clock - a trusted connect writes the host time into the mount",
          "[rainbowastro][telescope][unit]") {
    Rig rig;
    trust_host_clock();
    rig.connect_paused();
    CHECK(rig.sent_exactly(":SG-10#", 1));
    CHECK(rig.sent_exactly(":SC", 1));
    CHECK(rig.sent_exactly(":SL", 1));
    CHECK(near_host_now(rig.d().get_utc_date()));
    CHECK(rig.mount.protocol_violations().empty());
}

// Falsified by: rainbowastro_telescope_driver.cpp read_mount_clock_locked() writing the host clock when the mount's
// UTC offset is unknown (it would write the local time with a guessed zone).
TEST_CASE("Rainbow Astro host clock - a trusted connect leaves a mount with no UTC offset alone",
          "[rainbowastro][telescope][unit]") {
    Rig rig;
    trust_host_clock();
    rig.mount.go_silent(":GG#");
    rig.connect_paused();
    CHECK(rig.mount.count(":SG") == 0);
    CHECK(rig.mount.count(":SL") == 0);
    alpacacore::test::require_alpaca_error([&] { (void)rig.d().get_utc_date(); },
                                           alpacacore::AlpacaError::InvalidOperation);
}

// Falsified by: rainbowastro_telescope_driver.cpp on_host_clock_changed() not starting run_clock_resync() while
// connected, or run_clock_resync() writing on an untrusted host clock.
TEST_CASE("Rainbow Astro host clock - a host clock change while connected re-syncs the mount clock once",
          "[rainbowastro][telescope][unit]") {
    Rig rig;
    TelescopeDriver& d = rig.d();
    rig.connect_paused();
    REQUIRE(rig.mount.count(":SL") == 0);

    SECTION("a step the router latched trust for") {
        alpacacore::util::HostClockTrust::mark_set("test step");
        d.on_host_clock_changed(kStepped);
        REQUIRE(resync_done(d));
        CHECK(rig.sent_exactly(":SL", 1));
        CHECK(rig.sent_exactly(":SG-10#", 1));
        CHECK(near_host_now(d.get_utc_date()));
    }
    SECTION("the host clock became trusted") {
        trust_host_clock();
        d.on_host_clock_changed(kBecameTrusted);
        REQUIRE(resync_done(d));
        CHECK(rig.sent_exactly(":SL", 1));
    }
    SECTION("a step on a host clock that is still untrusted writes nothing") {
        d.on_host_clock_changed(kStepped);
        REQUIRE(resync_done(d));
        CHECK(rig.mount.count(":SL") == 0);
    }
    SECTION("a change while disconnected is dropped") {
        d.set_connected(false);
        alpacacore::util::HostClockTrust::mark_set("test step");
        d.on_host_clock_changed(kStepped);
        CHECK_FALSE(rainbow::clock_resync_running_for_testing(d));
        CHECK(rig.mount.count(":SL") == 0);
    }
    CHECK(rig.mount.protocol_violations().empty());
}

// Falsified by: rainbowastro_telescope_driver.cpp run_clock_resync() writing without the motion_active_locked() check
// (the mount aims a GOTO by its clock).
TEST_CASE("Rainbow Astro host clock - a re-sync waits out a GOTO before it writes the mount clock",
          "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(120));
    Rig rig;
    TelescopeDriver& d = rig.d();
    rig.mount.set_tracking(true);
    rig.connect();
    const auto target = rig.meridian_target();
    d.slew_to_coordinates_async(target.first, target.second);
    REQUIRE(rig.sent(":MS#"));

    alpacacore::util::HostClockTrust::mark_set("test step");
    d.on_host_clock_changed(kStepped);
    REQUIRE(wait_until([&] { return rig.clock.waiter_count() >= 3; }));  // poll, GOTO body, re-sync
    CHECK(rig.mount.count(":SL") == 0);
    rig.run_for(1000ms);
    CHECK(rig.mount.count(":SL") == 0);  // still slewing

    REQUIRE(rig.step_until([&] { return !d.get_slewing(); }));
    REQUIRE(rig.step_until([&] { return !rainbow::clock_resync_running_for_testing(d); }, 500ms));
    CHECK(rig.sent_exactly(":SL", 1));
    CHECK(near_host_now(d.get_utc_date()));
    CHECK(rig.mount.protocol_violations().empty());
}

// Falsified by: rainbowastro_telescope_driver.cpp run_clock_resync() not comparing utc_write_generation_ with the
// generation it was decided at (it would write the host clock over the client's newer value).
TEST_CASE("Rainbow Astro host clock - a client UTCDate write after the host clock change wins",
          "[rainbowastro][telescope][unit]") {
    Rig rig;
    TelescopeDriver& d = rig.d();
    rig.connect_paused();
    const auto client_utc =
        std::chrono::floor<std::chrono::seconds>(std::chrono::system_clock::now()) + std::chrono::hours(1);
    std::atomic<bool> wrote{false};
    rainbow::set_clock_resync_before_lock_hook_for_testing(d, [&] {
        if (!wrote.exchange(true)) d.set_utc_date(client_utc);
    });
    alpacacore::util::HostClockTrust::mark_set("test step");
    d.on_host_clock_changed(kStepped);
    REQUIRE(resync_done(d));
    rainbow::set_clock_resync_before_lock_hook_for_testing(d, {});
    CHECK(wrote.load());
    CHECK(rig.sent_exactly(":SL", 1));  // the client's alone
    const auto read = d.get_utc_date();
    CHECK((read > client_utc ? read - client_utc : client_utc - read) <= 2s);
    CHECK(rig.mount.protocol_violations().empty());
}

// Falsified by: rainbowastro_protocol_wrapper.cpp read_clock() pairing the first :GC# with :GL# without the second
// date read: a read that straddles the mount's local midnight would give a UTC a day early.
TEST_CASE("Rainbow Astro host clock - a clock read across the mount's local midnight reads the new day",
          "[rainbowastro][telescope][unit]") {
    Rig rig;
    // The first date read is the evening before (the mount's day turned over before :GL#).
    rig.mount.override_reply(":GC#", ":GC12/31/25#", 1);
    rig.connect_paused();
    const auto zero = std::chrono::sys_days{std::chrono::year{2026} / 1 / 1};
    const auto expected =
        std::chrono::system_clock::time_point{zero} +
        std::chrono::duration_cast<std::chrono::system_clock::duration>(rig.clock.now().time_since_epoch());
    const auto read = rig.d().get_utc_date();
    CHECK((read > expected ? read - expected : expected - read) <= 2s);
    CHECK(rig.sent_exactly(":GC#", 2));
    CHECK(rig.sent_exactly(":GL#", 2));
    CHECK(rig.mount.protocol_violations().empty());
}

// Falsified by: rainbowastro_telescope_driver.cpp start_clock_resync_transition_locked() letting a refused start out
// of the noexcept hook (std::terminate), for a std::exception and for any other throw.
TEST_CASE("Rainbow Astro host clock - a re-sync that cannot start is logged", "[rainbowastro][telescope][unit]") {
    Rig rig;
    TelescopeDriver& d = rig.d();
    rig.connect_paused();
    const bool std_exception = GENERATE(true, false);
    CAPTURE(std_exception);
    rainbow::set_slot_spawn_for_testing(d, rainbow::SlotForTesting::ClockResync,
                                        [std_exception](std::function<void()>) -> std::thread {
                                            if (std_exception) throw std::runtime_error("no thread");
                                            throw 42;
                                        });
    alpacacore::util::HostClockTrust::mark_set("test step");
    CHECK_NOTHROW(d.on_host_clock_changed(kStepped));
    CHECK_FALSE(rainbow::clock_resync_running_for_testing(d));
    CHECK(rig.mount.count(":SL") == 0);
}

// Falsified by: rainbowastro_telescope_driver.cpp run_clock_resync() writing the clock after a Disconnect or a lost
// link a client command saw, with no UTC offset, or letting an unconfirmed write out of the re-sync slot.
TEST_CASE("Rainbow Astro host clock - a re-sync that writes nothing", "[rainbowastro][telescope][unit]") {
    Rig rig;
    TelescopeDriver& d = rig.d();
    std::thread disconnector;
    // The Disconnect empties the re-sync slot before the body that started it returns, so the slot reads idle while
    // the hook may still be storing `disconnector`: the case waits for this flag before it touches the thread.
    std::atomic<bool> disconnector_stored{false};
    bool expect_disconnector = false;
    int writes = 0;
    SECTION("a Disconnect while the re-sync starts") {
        rig.connect_paused();
        expect_disconnector = true;
        rainbow::set_clock_resync_before_lock_hook_for_testing(d, [&] {
            disconnector = std::thread([&] { d.set_connected(false); });
            disconnector_stored.store(true);
            (void)wait_until([&] { return !d.get_connected(); });
        });
    }
    SECTION("a client command saw the link drop") {
        rig.connect_paused();
        rainbow::set_clock_resync_before_lock_hook_for_testing(d, [&] {
            REQUIRE(rig.mount.drop_link());
            try {
                d.set_tracking(true);
            } catch (const std::exception&) {  // NOLINT(bugprone-empty-catch): the loss is the point
            }
        });
    }
    SECTION("the mount's UTC offset is unknown") {
        rig.mount.go_silent(":GG#");
        rig.connect_paused();
    }
    SECTION("the write is not confirmed") {
        rig.connect_paused();
        rig.mount.override_reply(":GC#", ":GC01/01/20#", 2);  // both date reads around :GL#
        writes = 1;
    }
    alpacacore::util::HostClockTrust::mark_set("test step");
    d.on_host_clock_changed(kStepped);
    REQUIRE(resync_done(d));
    if (expect_disconnector) {
        REQUIRE(wait_until([&] { return disconnector_stored.load(); }));
        disconnector.join();
    }
    CHECK(rig.sent_exactly(":SL", writes));
}

// Falsified by: rainbowastro_telescope_driver.cpp run_clock_resync() waiting past kHostClockResyncMotionBound for a
// mount that keeps moving (the re-sync slot would never end).
TEST_CASE("Rainbow Astro host clock - a re-sync gives up on a mount that keeps moving",
          "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(120));
    Rig rig;
    TelescopeDriver& d = rig.d();
    rig.mount.set_cl_override(true);
    rig.connect();
    alpacacore::util::HostClockTrust::mark_set("test step");
    d.on_host_clock_changed(kStepped);
    REQUIRE(rig.step_until([&] { return !rainbow::clock_resync_running_for_testing(d); }, 10000ms));
    CHECK(rig.mount.count(":SL") == 0);
}

// Falsified by: rainbowastro_telescope_driver.cpp set_status_poll_paused_for_testing() not restarting the poll,
// poll_status_tick_for_testing() ticking while disconnected, or create_rainbowastro_telescope_deferred() taking a
// null resolver.
TEST_CASE("Rainbow Astro Telescope Driver - the test seams", "[rainbowastro][telescope][unit]") {
    Rig rig;
    TelescopeDriver& d = rig.d();
    CHECK_FALSE(rainbow::poll_status_tick_for_testing(d, 0));
    rig.connect_paused();
    const int reads = rig.mount.count(":GR#");
    rainbow::set_status_poll_paused_for_testing(d, false);
    REQUIRE(rig.step_until([&] { return rig.mount.count(":GR#") > reads; }, 500ms));
    alpacacore::test::require_alpaca_error([] { (void)rainbow::create_rainbowastro_telescope_deferred(0, nullptr); },
                                           alpacacore::AlpacaError::InvalidValue);
}
