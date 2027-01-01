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

// open-astro#575, Celestron: the async slew task dispatches the GOTO (HC "r"
// or the AUX MC_GOTO_FAST passthrough) on its own thread; a hand controller
// that never acknowledges it made the task log "Async slew dispatch failed"
// and drop Slewing to false. The next Slewing read must return an Alpaca
// error instead (contract reference in test_skywatcher_async_slew_failure.cpp).

#include <alpacacore/catalog/builtin_catalog.h>
#include <alpacacore/catalog/device_catalog.h>
#include <alpacacore/telescope_driver.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/motion_guards.h>
#include <alpacacore/vendor/celestron/celestron_telescope_driver.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <exception>
#include <functional>
#include <future>
#include <memory>
#include <mutex>
#include <numbers>
#include <optional>
#include <string>
#include <system_error>
#include <thread>
#include <tuple>
#include <utility>
#include <vector>

#include "catch2_compat.h"
#include "concurrency_stress.h"  // settle_connected
#include "driver_rig.h"
#include "fake_celestron_handset.h"
#include "fake_mount_server.h"
#include "fake_task_clock.h"
#include "nexstar_hc_wire.h"

namespace {

using Clock = std::chrono::steady_clock;
using alpacacore::test::require_alpaca_error;

// The fake mount reports pier W at longitude 0, and the driver refuses a forced
// meridian flip whenever the target's
// hour angle is negative. A fixed RA made that depend on the wall clock, so the
// cases failed for about half of every UTC day. One hour west of the local
// sidereal time (HA = +1 h, the driver's own GMST formula) never flips.
double no_flip_ra_hours() {
    const double days =
        std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count() / 86400.0;
    const double d = 2440587.5 + days - 2451545.0;
    const double lst_hours = std::fmod(std::fmod(280.46061837 + 360.98564736629 * d, 360.0) + 360.0, 360.0) / 15.0;
    return std::fmod(lst_hours - 1.0 + 24.0, 24.0);
}

using alpacacore::test::CelestronTracking;
using alpacacore::test::FakeCelestronHandset;
using alpacacore::test::wait_until;
using namespace std::chrono_literals;

// This file's handset: a CGX-L-class GEM (model 24, HC 5.35, pier W) tracking EQ North, at 12AB0500,20000500.
std::shared_ptr<FakeCelestronHandset> make_handset(
    alpacacore::util::TaskClock& clock = alpacacore::util::default_task_clock()) {
    return std::make_shared<FakeCelestronHandset>(clock, CelestronTracking::EqNorth, "12AB0500,20000500#");
}

// The reply timeout of the cases whose handset leaves an exchange unanswered (silent, a rejected GOTO, tracking write,
// position or stop): each such exchange costs it in real time, and none of those cases is about its length (#3274).
// The fake answers every other exchange at once.
constexpr int kUnansweredTimeoutMs = 300;

alpacacore::vendor::celestron::ConnectionInfo endpoint(int port, int timeout_ms = 1000) {
    alpacacore::vendor::celestron::ConnectionInfo info;
    info.type = alpacacore::vendor::celestron::ConnectionType::Network;
    info.host = "127.0.0.1";
    info.tcp_port = port;
    info.response_timeout_ms = timeout_ms;
    return info;
}

std::unique_ptr<alpacacore::TelescopeDriver> make_driver(int port, alpacacore::util::TaskClock& clock,
                                                         int timeout_ms = 1000) {
    return alpacacore::vendor::celestron::create_celestron_telescope_with_site(
        0, endpoint(port, timeout_ms), std::nullopt, std::nullopt, std::nullopt, std::nullopt,
        alpacacore::vendor::celestron::CelestronAlignmentSetting::Auto, clock);
}

// step_until() with room for a handset reply that times out in real time.
bool advance_until(alpacacore::test::FakeTaskClock& clock, const std::function<bool()>& pred,
                   std::chrono::milliseconds step = std::chrono::milliseconds(250)) {
    return alpacacore::test::step_until(
        clock, pred, {.step = step, .limit = std::chrono::minutes(10), .rendezvous = std::chrono::seconds(5)});
}

// Runs fn and returns what it threw, or nullopt, so a test's own std::thread body fails its case after join() instead
// of letting the exception reach std::terminate and end the test binary (#2585).
template <typename Fn>
std::optional<std::string> thrown_by(Fn&& fn) {
    try {
        fn();
    } catch (const std::exception& ex) {
        return std::string(ex.what());
    } catch (...) {
        return std::string("non-std exception");
    }
    return std::nullopt;
}

// Runs a blocking driver call on its own thread, stepping the clock until it returns, then rethrows what it threw.
// `started` must hold, on real time, before the first step: a task parked on the clock from before the call (a pulse
// timer the call reaps) would otherwise satisfy the rendezvous while the call is still on the socket, and virtual
// time would run ahead of it.
template <typename Fn>
void run_virtual(alpacacore::test::FakeTaskClock& clock, Fn&& fn, const std::function<bool()>& started) {
    std::exception_ptr error;
    std::atomic<bool> done{false};
    std::thread caller([&] {
        try {
            fn();
        } catch (...) {
            error = std::current_exception();
        }
        done.store(true);
    });
    const bool began = wait_until([&] { return started() || done.load(); }, 5s);
    // Only the blocking caller can ask for its next time step. A paused status poll still owns a clock waiter;
    // advancing for it while the caller is exchanging position samples can exhaust the 120 s landing deadline.
    const bool finished =
        began && alpacacore::test::step_until(clock, [&] { return done.load(); },
                                              {.limit = 10min, .rendezvous = 60s, .on_thread = caller.get_id()});
    // Releases a hung caller (it may park again) so the thread can join.
    alpacacore::test::join_or_abort(caller, [&] { return done.load(); }, clock, std::chrono::hours(1));
    REQUIRE(began);
    REQUIRE(finished);
    if (error) std::rethrow_exception(error);
}

// Threw only for the driver-specific DriverException (0x500) the #575 contract
// requires; any other code is ThrewOther, so a changed code fails the tests.
enum class SlewingRead : std::uint8_t { True, False, Threw, ThrewOther };

SlewingRead read_slewing(alpacacore::TelescopeDriver& driver, std::string* message = nullptr) {
    try {
        return driver.get_slewing() ? SlewingRead::True : SlewingRead::False;
    } catch (const alpacacore::AlpacaException& ex) {
        if (message) *message = ex.what();
        return ex.error_code() == alpacacore::AlpacaError::DriverException ? SlewingRead::Threw
                                                                           : SlewingRead::ThrewOther;
    }
}

}  // namespace

TEST_CASE("Celestron Telescope Driver - all four equatorial slews are refused while Tracking is false",
          "[celestron][telescope][async][tracking-guard]") {
    auto st = make_handset();
    st->tracking_on.store(false);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::celestron::create_celestron_telescope(0, endpoint(server.port()));
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    REQUIRE_FALSE(driver->get_tracking());
    const double ra = no_flip_ra_hours();

    using alpacacore::test::require_alpaca_error;
    // Argument validation comes first: a bad Dec is InvalidValue even with Tracking off.
    require_alpaca_error([&] { driver->slew_to_coordinates(ra, 95.0); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&] { driver->slew_to_coordinates_async(ra, 95.0); }, alpacacore::AlpacaError::InvalidValue);

    require_alpaca_error([&] { driver->slew_to_coordinates(ra, 20.0); }, alpacacore::AlpacaError::InvalidOperation);
    require_alpaca_error([&] { driver->slew_to_coordinates_async(ra, 20.0); },
                         alpacacore::AlpacaError::InvalidOperation);
    driver->set_target_right_ascension(ra);
    driver->set_target_declination(20.0);
    require_alpaca_error([&] { driver->slew_to_target(); }, alpacacore::AlpacaError::InvalidOperation);
    require_alpaca_error([&] { driver->slew_to_target_async(); }, alpacacore::AlpacaError::InvalidOperation);

    // Nothing reached the mount, and the driver is not slewing.
    CHECK_FALSE(wait_until([&] { return st->goto_count.load() != 0; }, 300ms));
    CHECK(st->cancel_goto_count.load() == 0);
    CHECK_FALSE(driver->get_slewing());

    // With Tracking on (re-read on the next connect) the same call goes through.
    driver->set_connected(false);
    st->tracking_on.store(true);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    REQUIRE(driver->get_tracking());
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(ra, 20.0));
    CHECK(wait_until([&] { return st->goto_count.load() != 0; }, 3s));
    driver->set_connected(false);
}

TEST_CASE("Celestron async - a GOTO the hand controller never acknowledges surfaces through Slewing (#575)",
          "[celestron][telescope][async][slewfailure]") {
    auto st = make_handset();
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver =
        alpacacore::vendor::celestron::create_celestron_telescope(0, endpoint(server.port(), kUnansweredTimeoutMs));
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));

    st->reject_goto.store(true);
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(no_flip_ra_hours(), 20.0));
    // True: published before the task ran. Threw: the task won mutex_ first
    // and its dispatch already failed -- never a silent False.
    const SlewingRead first = read_slewing(*driver);
    REQUIRE((first == SlewingRead::True || first == SlewingRead::Threw));

    std::string message;
    REQUIRE(wait_until([&] { return read_slewing(*driver, &message) == SlewingRead::Threw; }, 10s));
    CHECK_FALSE(message.empty());
    CHECK(message.find("Slew") != std::string::npos);
    CHECK(read_slewing(*driver) == SlewingRead::Threw);  // preserved, not one-shot
    CHECK_FALSE(driver->get_at_home());                  // a GOTO failure does not compromise the home flag

    // A retried initiator against a responsive controller clears it.
    st->reject_goto.store(false);
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(no_flip_ra_hours(), 20.0));
    CHECK(read_slewing(*driver) == SlewingRead::True);
    REQUIRE(wait_until([&] { return st->goto_count.load() > 0; }, 5s));
    REQUIRE(wait_until([&] { return read_slewing(*driver) == SlewingRead::False; }, 15s));
    CHECK(st->goto_count.load() == 1);  // the retried slew sends exactly one GOTO
    driver->set_connected(false);
}

// #4050: while an async slew or its landing check owns the mount, SyncToCoordinates must be refused with
// InvalidOperation so it cannot shift coordinates out from under await_landing() and cause a false far miss.
TEST_CASE("Celestron async - SyncToCoordinates is refused while a slew is in progress (#4050)",
          "[celestron][telescope][async][slewfailure]") {
    auto st = make_handset();
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver =
        alpacacore::vendor::celestron::create_celestron_telescope(0, endpoint(server.port(), kUnansweredTimeoutMs));
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));

    st->goto_never_ends.store(true);
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(no_flip_ra_hours(), 20.0));
    REQUIRE(wait_until([&] { return st->goto_count.load() > 0; }, 5s));
    REQUIRE(read_slewing(*driver) == SlewingRead::True);
    const int syncs_before = st->received('s').load() + st->received('S').load();
    require_alpaca_error([&] { driver->sync_to_coordinates(std::fmod(no_flip_ra_hours() + 0.5, 24.0), 20.0); },
                         alpacacore::AlpacaError::InvalidOperation);
    CHECK(st->received('s').load() + st->received('S').load() == syncs_before);
    st->goto_never_ends.store(false);
    driver->set_connected(false);
}

// #4050: the same for the blocking SlewToCoordinates, which runs on its caller's thread and holds no slew slot: a Sync
// from another client is refused until the call returns, and accepted after it.
TEST_CASE("Celestron async - SyncToCoordinates is refused while a blocking slew runs (#4050)",
          "[celestron][telescope][async][slewfailure]") {
    auto st = make_handset();
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver =
        alpacacore::vendor::celestron::create_celestron_telescope(0, endpoint(server.port(), kUnansweredTimeoutMs));
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));

    const auto syncs = [&] { return st->received('s').load() + st->received('S').load(); };
    const double ra = no_flip_ra_hours();
    st->goto_never_ends.store(true);
    std::optional<std::string> slew_error;
    std::thread slewer([&] { slew_error = thrown_by([&] { driver->slew_to_coordinates(ra, 20.0); }); });
    const bool dispatched = wait_until([&] { return st->goto_count.load() > 0; }, 5s);
    const int syncs_before = syncs();
    const auto refused = alpacacore::test::error_code_of([&] { driver->sync_to_coordinates(ra, 20.0); });
    const int syncs_after = syncs();
    st->goto_never_ends.store(false);
    slewer.join();
    REQUIRE(dispatched);
    CHECK(refused == alpacacore::AlpacaError::InvalidOperation);
    CHECK(syncs_after == syncs_before);
    CHECK(slew_error.value_or("") == "");

    CHECK(read_slewing(*driver) == SlewingRead::False);
    CHECK_NOTHROW(driver->sync_to_coordinates(ra, 20.0));
    CHECK(syncs() == syncs_before + 1);
    driver->set_connected(false);
}

TEST_CASE("Celestron MoveAxis - failed dispatch preserves a stored slew error",
          "[celestron][telescope][async][slewfailure]") {
    auto st = make_handset();
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver =
        alpacacore::vendor::celestron::create_celestron_telescope(0, endpoint(server.port(), kUnansweredTimeoutMs));
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));

    st->reject_goto.store(true);
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(no_flip_ra_hours(), 20.0));
    REQUIRE(wait_until([&] { return read_slewing(*driver) == SlewingRead::Threw; }, 10s));

    // The controller takes the rate command and never answers it: a reply timeout, the link stays up (a reset
    // connection is a lost link at once, decision 0009 rule 2a, #2718).
    st->reject_goto.store(false);
    st->silent.store(true);
    try {
        driver->move_axis(0, 0.5);
        FAIL("MoveAxis returned although the controller did not answer");
    } catch (const alpacacore::AlpacaException& ex) {
        CHECK(ex.error_code() == alpacacore::AlpacaError::DriverException);
    }
    CHECK(read_slewing(*driver) == SlewingRead::Threw);
    driver->set_connected(false);
}

TEST_CASE("Celestron MoveAxis - successful dispatch clears a stored slew error",
          "[celestron][telescope][async][slewfailure]") {
    auto st = make_handset();
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver =
        alpacacore::vendor::celestron::create_celestron_telescope(0, endpoint(server.port(), kUnansweredTimeoutMs));
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));

    st->reject_goto.store(true);
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(no_flip_ra_hours(), 20.0));
    REQUIRE(wait_until([&] { return read_slewing(*driver) == SlewingRead::Threw; }, 10s));

    st->reject_goto.store(false);
    REQUIRE_NOTHROW(driver->move_axis(0, 0.5));
    CHECK(driver->get_slewing());
    REQUIRE_NOTHROW(driver->move_axis(0, 0.0));
    // The GOTO can have reached the mount, so this stop is for both axes and Slewing waits for its check (#4014).
    CHECK(wait_until([&] { return !driver->get_slewing(); }, 10s));
    driver->set_connected(false);
}

// #2431: a MoveAxis supersedes a slew body without joining it. While that body still runs, its published
// slewing_cached_ (false) must not hide the axis the MoveAxis set moving. The body is held right after its GOTO
// exchange, before it publishes anything, so the order of the two checks in get_slewing() decides the read.
TEST_CASE("Celestron MoveAxis - Slewing reads the moving axis while a superseded slew body still runs",
          "[celestron][telescope][async][slewfailure]") {
    auto st = make_handset();
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::celestron::create_celestron_telescope(0, endpoint(server.port()));
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));

    std::atomic<bool> held{false};
    std::promise<void> release;
    std::shared_future<void> released = release.get_future().share();
    const alpacacore::vendor::celestron::SlewBodyHook hold = [&held, released](const auto&) {
        held.store(true);
        (void)released.wait_for(std::chrono::seconds(5));  // bounded, so a regression fails instead of hanging
    };
    alpacacore::vendor::celestron::nexstar_seams_for_testing(*driver).slew_body.set(
        [hold](alpacacore::vendor::celestron::SlewBodyStep step) {
            return step == alpacacore::vendor::celestron::SlewBodyStep::Dispatched
                       ? hold
                       : alpacacore::vendor::celestron::SlewBodyHook{};
        });
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(no_flip_ra_hours(), 20.0));
    REQUIRE(wait_until([&] { return held.load(); }, 5s));

    REQUIRE_NOTHROW(driver->move_axis(0, 0.5));  // supersedes the held body without joining it
    CHECK(driver->get_slewing());                // the moving axis, not the body's published false
    release.set_value();
    REQUIRE_NOTHROW(driver->move_axis(0, 0.0));
    alpacacore::vendor::celestron::nexstar_seams_for_testing(*driver).slew_body.set(nullptr);
    driver->set_connected(false);
}

// #3921: the landing's tracking restore must not write the old mode after a client's Tracking=false. The handset holds
// its answer to the client's T 0 while the landing reaches its restore, so the restore meets that write on the wire.
TEST_CASE("Celestron Tracking - Tracking=false during a slew's landing is not undone by the slew's restore (#3921)",
          "[celestron][telescope][async]") {
    alpacacore::test::Latch tracking_off;
    alpacacore::test::Latch landed;
    std::atomic<bool> restore_queued{false};
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server([answer = st->responder(), &tracking_off](const std::string& chunk) {
        if (chunk.size() > 1 && chunk[0] == 'T' && chunk[1] == 0) tracking_off.block();
        return answer(chunk);
    });
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock, 6000);  // longer than the hold
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    alpacacore::vendor::celestron::set_status_poll_paused_for_testing(*driver, true);

    auto& seams = alpacacore::vendor::celestron::nexstar_seams_for_testing(*driver);
    const alpacacore::vendor::celestron::SlewBodyHook hold = [&landed](const auto&) { landed.block(); };
    seams.slew_body.set([hold](alpacacore::vendor::celestron::SlewBodyStep step) {
        return step == alpacacore::vendor::celestron::SlewBodyStep::Landed
                   ? hold
                   : alpacacore::vendor::celestron::SlewBodyHook{};
    });
    seams.send_queued.set([&restore_queued] { restore_queued.store(true); });
    driver->slew_to_coordinates_async(no_flip_ra_hours(), 20.0);
    REQUIRE(advance_until(clock, [&] { return landed.wait_entered(0ms); }));

    auto off = std::async(std::launch::async, [&] { driver->set_tracking(false); });
    REQUIRE(tracking_off.wait_entered(5s));
    landed.release();
    // Lets the restore reach the send gate behind the held T 0. A driver that sends T 0 around the gate never queues
    // the restore there, and the bound gives that restore the time to read the old mode.
    static_cast<void>(wait_until([&] { return restore_queued.load(); }, 500ms));
    tracking_off.release();
    REQUIRE_NOTHROW(off.get());
    REQUIRE(advance_until(clock, [&] { return !driver->get_slewing(); }));

    std::vector<int> modes;
    {
        std::lock_guard<std::mutex> lock(st->command_mutex);
        for (const auto& command : st->commands) {
            if (command.size() > 1 && command[0] == 'T') modes.push_back(static_cast<unsigned char>(command[1]));
        }
    }
    CHECK(modes == std::vector<int>{0});
    driver->set_connected(false);
}

// #3921: a blocking slew that a later alignment query could still refuse had already ended the jog's cap by then, with
// no stop sent. The handset answers the first J of the slew and no later one.
TEST_CASE("Celestron SlewToCoordinates - no alignment query can fail a blocking slew that took the mount (#3921)",
          "[celestron][telescope][async][slewfailure]") {
    std::atomic<bool> slewing{false};
    std::atomic<int> alignment_queries{0};
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(
        [answer = st->responder(), &slewing, &alignment_queries](const std::string& chunk) {
            if (slewing.load() && !chunk.empty() && chunk[0] == 'J' && alignment_queries.fetch_add(1) > 0) {
                return std::string();
            }
            return answer(chunk);
        });
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock, kUnansweredTimeoutMs);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    alpacacore::vendor::celestron::set_status_poll_paused_for_testing(*driver, true);

    driver->move_axis(0, 0.5);
    slewing.store(true);
    const auto refused = thrown_by([&] {
        run_virtual(
            clock, [&] { driver->slew_to_coordinates(no_flip_ra_hours(), 20.0); },
            [&] { return alignment_queries.load() > 0; });
    });
    CHECK(refused.value_or("") == "");
    CHECK(st->goto_count.load() == 1);
    CHECK(alignment_queries.load() == 1);
    driver->set_connected(false);
}

// #3921: AtHome says the mount stands at home. Tracking and a guide pulse move it away; Tracking off and a pulse too
// short for one 10 ms guide step do not.
TEST_CASE("Celestron AtHome - Tracking=true or a guide pulse ends it (#3921)", "[celestron][telescope][pulseguide]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    alpacacore::vendor::celestron::set_status_poll_paused_for_testing(*driver, true);
    driver->find_home();
    REQUIRE(alpacacore::vendor::celestron::poll_status_now_for_testing(*driver));  // MC_LEVEL_DONE answers done
    REQUIRE(driver->get_at_home());

    SECTION("Tracking=true") {
        driver->set_tracking(false);
        REQUIRE(driver->get_at_home());
        driver->set_tracking(true);
    }
    SECTION("PulseGuide") {
        REQUIRE(driver->get_tracking());  // a FindHome can end with the mount tracking; off, the pulse is refused
        driver->pulse_guide(0, 0);
        REQUIRE(driver->get_at_home());
        driver->pulse_guide(0, 100);
    }
    CHECK_FALSE(driver->get_at_home());
    driver->set_connected(false);
}

TEST_CASE("Celestron Unpark - a no-op Unpark clears a stored slew error",
          "[celestron][telescope][async][slewfailure]") {
    auto st = make_handset();
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver =
        alpacacore::vendor::celestron::create_celestron_telescope(0, endpoint(server.port(), kUnansweredTimeoutMs));
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));

    st->reject_goto.store(true);
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(no_flip_ra_hours(), 20.0));
    REQUIRE(wait_until([&] { return read_slewing(*driver) == SlewingRead::Threw; }, 10s));

    // An Unpark with no park in flight claims nothing and joins nothing (decision 0006): the failing body finishes its
    // own failure, so Slewing reads false once its stop is answered, not necessarily when Unpark returns.
    REQUIRE_NOTHROW(driver->unpark());
    CHECK(wait_until([&] { return read_slewing(*driver) == SlewingRead::False; }, 5s));
    driver->set_connected(false);
}

TEST_CASE("Celestron async - HC completion-poll failure persists through Slewing",
          "[celestron][telescope][async][slewfailure]") {
    auto st = make_handset();
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver =
        alpacacore::vendor::celestron::create_celestron_telescope(0, endpoint(server.port(), kUnansweredTimeoutMs));
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));

    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(no_flip_ra_hours(), 20.0));
    REQUIRE(wait_until([&] { return st->goto_count.load() > 0; }, 5s));
    st->silent.store(true);  // The hand controller stops answering its "L" status query.

    std::string message;
    // The poll's link fault may be latched before the slew body stores its own error: wait for the stored one.
    REQUIRE(wait_until(
        [&] {
            return read_slewing(*driver, &message) == SlewingRead::Threw &&
                   message.find("Slew completion polling failed") != std::string::npos;
        },
        10s));
    CHECK(read_slewing(*driver) == SlewingRead::Threw);
    driver->set_connected(false);
}

TEST_CASE("Celestron Slewing - a direct hardware status-poll failure is propagated",
          "[celestron][telescope][async][slewfailure]") {
    auto st = make_handset();
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::celestron::create_celestron_telescope(0, endpoint(server.port()));
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));

    // The status poll asks the mount for Slewing (the getter serves its frame): pause its own ticks and drive it.
    alpacacore::vendor::celestron::set_status_poll_paused_for_testing(*driver, true);
    const int polls_before = st->slew_status_polls.load();
    st->malformed_slew_status.store(1);
    alpacacore::vendor::celestron::poll_status_now_for_testing(*driver);
    CHECK_FALSE(driver->get_slewing());  // the last good frame is served while the fault is young
    alpacacore::vendor::celestron::poll_status_now_for_testing(*driver);
    CHECK_FALSE(driver->get_slewing());
    alpacacore::vendor::celestron::poll_status_now_for_testing(*driver);
    try {
        static_cast<void>(driver->get_slewing());
        FAIL("Slewing returned the cached state after three status polls failed");
    } catch (const alpacacore::AlpacaException& ex) {
        CHECK(ex.error_code() == alpacacore::AlpacaError::DriverException);
        // The module's fixed fault text: the exchange error can carry handset reply bytes (CWE-117).
        CHECK(std::string(ex.what()).find("communications compromised") != std::string::npos);
    }
    CHECK(st->slew_status_polls.load() - polls_before == 3);
    CHECK(st->cancel_goto_count.load() == 0);  // an idle status GET does not stop a mount
    driver->set_connected(false);
}

TEST_CASE("Celestron async - one bad HC or MC status poll recovers before the failure threshold",
          "[celestron][telescope][async][slewfailure]") {
    for (const bool motor_controller : {false, true}) {
        alpacacore::test::FakeTaskClock clock;
        auto st = make_handset(clock);
        st->goto_never_ends.store(true);
        if (motor_controller) {
            st->firmware_major.store(0);
            st->firmware_minor.store(0);
            st->invalid_next_mc_slew_status.store(true);
        } else {
            st->malformed_next_slew_status.store(true);
        }
        alpacacore::test::FakeMountServer server(st->responder());
        REQUIRE(server.ok());
        auto driver = make_driver(server.port(), clock);
        REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
        // The status poll's own L reads would add to the count this case pins: pause its ticks.
        alpacacore::vendor::celestron::set_status_poll_paused_for_testing(*driver, true);

        REQUIRE_NOTHROW(driver->slew_to_coordinates_async(no_flip_ra_hours(), 20.0));
        REQUIRE(wait_until([&] { return st->goto_count.load() > 0; }, 5s));
        const auto poll_count = [&] {
            return motor_controller ? st->slew_done_count.load() : st->slew_status_polls.load();
        };
        REQUIRE(advance_until(clock, [&] { return poll_count() >= 2; }, std::chrono::milliseconds(250)));
        CHECK(st->cancel_goto_count.load() == 0);
        CHECK(driver->get_slewing());

        const int after_recovery = poll_count();
        if (motor_controller) {
            st->invalid_mc_slew_status.store(true);
        } else {
            st->malformed_slew_status.store(1);
        }
        REQUIRE(advance_until(clock, [&] { return st->cancel_goto_count.load() > 0; }, std::chrono::milliseconds(250)));
        CHECK(poll_count() - after_recovery == 3);
        std::string message;
        CHECK(read_slewing(*driver, &message) == SlewingRead::Threw);
        CHECK(message.find("3 consecutive failures") != std::string::npos);
        driver->set_connected(false);
    }
}

TEST_CASE("Celestron sync slew - three status-poll failures abort the wait",
          "[celestron][telescope][async][slewfailure]") {
    const bool stop_answered = GENERATE(false, true);
    const bool takeover = GENERATE(false, true);
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    st->goto_never_ends.store(true);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock, kUnansweredTimeoutMs);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    // The status poll's own L reads would add to the count this case pins: pause its ticks. It still parks on the
    // clock, so the slew's completion loop is the second waiter.
    alpacacore::vendor::celestron::set_status_poll_paused_for_testing(*driver, true);

    if (takeover) {
        using namespace alpacacore::vendor::celestron;
        nexstar_seams_for_testing(*driver).failure_stop.set([&](FailureStopStep step) {
            if (step != FailureStopStep::BeforePublish) return;
            driver->move_axis(0, 0.5);
        });
    }
    std::exception_ptr slew_error;
    std::atomic<bool> finished{false};
    std::thread slew([&] {
        try {
            driver->slew_to_coordinates(no_flip_ra_hours(), 20.0);
        } catch (...) {
            slew_error = std::current_exception();
        }
        finished.store(true);
    });
    const bool goto_dispatched = wait_until([&] { return st->goto_count.load() > 0; }, 5s);
    const bool waiting_for_poll = clock.wait_for_waiters(2, std::chrono::seconds(2));
    const int polls_before = st->slew_status_polls.load();
    st->reject_stop.store(!stop_answered);
    st->malformed_slew_status.store(1);
    clock.advance(std::chrono::seconds(9));
    clock.wait_for_woken_settled(std::chrono::seconds(2));
    const bool finished_after_bad_poll =
        advance_until(clock, [&] { return finished.load(); }, std::chrono::milliseconds(250));
    slew.join();
    REQUIRE(goto_dispatched);
    REQUIRE(waiting_for_poll);
    REQUIRE(finished_after_bad_poll);
    REQUIRE(slew_error);
    try {
        std::rethrow_exception(slew_error);
    } catch (const alpacacore::AlpacaException& ex) {
        CHECK(ex.error_code() == alpacacore::AlpacaError::DriverException);
        CHECK(std::string(ex.what()).find("invalid response") != std::string::npos);
    }
    CHECK(st->slew_status_polls.load() - polls_before == 3);
    std::string stored;
    if (takeover) {
        CHECK(read_slewing(*driver, &stored) == SlewingRead::True);
        if (stop_answered) {  // answered is not stopped, so this stop is for both axes and is checked (#4014)
            st->malformed_slew_status.store(0);
            driver->move_axis(0, 0.0);
            CHECK(advance_until(
                clock, [&] { return read_slewing(*driver) == SlewingRead::False; }, std::chrono::milliseconds(250)));
        } else {  // no stop reached the GOTO, so it still drives Dec (#4014)
            require_alpaca_error([&] { driver->move_axis(0, 0.0); }, alpacacore::AlpacaError::DriverException);
            CHECK(read_slewing(*driver) == SlewingRead::Threw);
        }
    } else {
        REQUIRE(read_slewing(*driver, &stored) == SlewingRead::Threw);
        CHECK(stored.find("3 consecutive failures") != std::string::npos);
        CHECK((stored.find("the mount may still be moving") != std::string::npos) == !stop_answered);
    }
    CHECK(st->command_count('M') > 0);
    CHECK((st->cancel_goto_count.load() > 0) == stop_answered);
    driver->set_connected(false);
}

TEST_CASE("Celestron sync slew - tracking restoration failure is propagated",
          "[celestron][telescope][async][slewfailure]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock, kUnansweredTimeoutMs);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    REQUIRE_NOTHROW(driver->set_tracking(true));

    std::exception_ptr slew_error;
    std::atomic<bool> finished{false};
    std::thread slew([&] {
        try {
            driver->slew_to_coordinates(no_flip_ra_hours(), 20.0);
        } catch (...) {
            slew_error = std::current_exception();
        }
        finished.store(true);
    });
    const bool goto_dispatched = wait_until([&] { return st->goto_count.load() > 0; }, 5s);
    const bool waiting_for_completion = clock.wait_for_waiters(2, std::chrono::seconds(2));  // + the status poll
    st->reject_next_tracking_write.store(true);
    clock.advance(std::chrono::seconds(9));
    clock.wait_for_woken_settled(std::chrono::seconds(2));
    // #2409: the landing gate reads the position twice, 500 ms apart, before the tracking restore.
    const bool finished_after_restore = advance_until(clock, [&] { return finished.load(); });
    slew.join();
    REQUIRE(goto_dispatched);
    REQUIRE(waiting_for_completion);
    REQUIRE(finished_after_restore);
    REQUIRE(slew_error);
    CHECK_FALSE(st->reject_next_tracking_write.load());
    try {
        std::rethrow_exception(slew_error);
    } catch (const alpacacore::AlpacaException& ex) {
        CHECK(ex.error_code() == alpacacore::AlpacaError::DriverException);
        CHECK(std::string(ex.what()).find("Celestron") != std::string::npos);
    }
    driver->set_connected(false);
}

TEST_CASE("Celestron async - motor-controller completion-poll failure persists through Slewing",
          "[celestron][telescope][async][slewfailure]") {
    auto st = make_handset();
    st->firmware_major.store(0);
    st->firmware_minor.store(0);  // no usable HC: use MC_GOTO_FAST and MC_SLEW_DONE
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver =
        alpacacore::vendor::celestron::create_celestron_telescope(0, endpoint(server.port(), kUnansweredTimeoutMs));
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));

    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(no_flip_ra_hours(), 20.0));
    // One GOTO per axis: muting after the first would fail the dispatch, not the completion poll.
    REQUIRE(wait_until([&] { return st->goto_count.load() >= 2; }, 5s));
    st->silent.store(true);  // The motor controllers stop answering MC_SLEW_DONE.

    std::string message;
    // The poll's link fault may be latched before the slew body stores its own error: wait for the stored one.
    REQUIRE(wait_until(
        [&] {
            return read_slewing(*driver, &message) == SlewingRead::Threw &&
                   message.find("Slew completion polling failed") != std::string::npos;
        },
        10s));
    CHECK(read_slewing(*driver) == SlewingRead::Threw);
    driver->set_connected(false);
}

TEST_CASE("Celestron async - invalid motor-controller completion status is rejected",
          "[celestron][telescope][async][slewfailure]") {
    auto st = make_handset();
    st->firmware_major.store(0);
    st->firmware_minor.store(0);  // no usable HC: use MC_GOTO_FAST and MC_SLEW_DONE
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::celestron::create_celestron_telescope(0, endpoint(server.port()));
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));

    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(no_flip_ra_hours(), 20.0));
    REQUIRE(wait_until([&] { return st->goto_count.load() > 0; }, 5s));
    st->invalid_mc_slew_status.store(true);
    std::string message;
    REQUIRE(wait_until([&] { return read_slewing(*driver, &message) == SlewingRead::Threw; }, 10s));
    CHECK(message.find("Motor-controller slew completion query returned an invalid response") != std::string::npos);
    driver->set_connected(false);
}

TEST_CASE("Celestron async - complete HC status replies are validated", "[celestron][telescope][async][slewfailure]") {
    for (const int malformed : {1, 2}) {
        auto st = make_handset();
        st->goto_never_ends.store(true);
        alpacacore::test::FakeMountServer server(st->responder());
        REQUIRE(server.ok());
        auto driver = alpacacore::vendor::celestron::create_celestron_telescope(0, endpoint(server.port()));
        REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));

        REQUIRE_NOTHROW(driver->slew_to_coordinates_async(no_flip_ra_hours(), 20.0));
        REQUIRE(wait_until([&] { return st->goto_count.load() > 0; }, 5s));
        st->malformed_slew_status.store(malformed);
        std::string message;
        REQUIRE(wait_until([&] { return read_slewing(*driver, &message) == SlewingRead::Threw; }, 10s));
        CHECK(st->slew_status_polls.load() > 0);
        CHECK(message.find("invalid response") != std::string::npos);
        driver->set_connected(false);
    }
}

TEST_CASE("Celestron async - slew timeout is a persistent failure", "[celestron][telescope][async][slewfailure]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    st->goto_never_ends.store(true);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));

    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(no_flip_ra_hours(), 20.0));
    REQUIRE(wait_until([&] { return st->goto_count.load() > 0; }, 5s));
    std::string message;
    const auto started = clock.now();
    REQUIRE(advance_until(
        clock, [&] { return read_slewing(*driver, &message) == SlewingRead::Threw; }, std::chrono::seconds(1)));
    CHECK(clock.now() - started <= std::chrono::seconds(125));  // the 120 s timeout itself, not only its message
    CHECK(message.find("timed out after 120s") != std::string::npos);
    CHECK(read_slewing(*driver) == SlewingRead::Threw);
    driver->set_connected(false);
}

TEST_CASE("Celestron async - tracking restoration failure is retained", "[celestron][telescope][async][slewfailure]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock, kUnansweredTimeoutMs);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    REQUIRE_NOTHROW(driver->set_tracking(true));

    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(no_flip_ra_hours(), 20.0));
    REQUIRE(wait_until([&] { return st->goto_count.load() > 0; }, 5s));
    st->reject_next_tracking_write.store(true);
    std::string message;
    REQUIRE(advance_until(
        clock, [&] { return read_slewing(*driver, &message) == SlewingRead::Threw; }, std::chrono::milliseconds(250)));
    CHECK(message.find("Slew completion handling failed") != std::string::npos);
    CHECK(read_slewing(*driver) == SlewingRead::Threw);
    driver->set_connected(false);
}

TEST_CASE("Celestron async - post-slew position-read failure is retained",
          "[celestron][telescope][async][slewfailure]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock, kUnansweredTimeoutMs);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    REQUIRE_NOTHROW(driver->set_tracking(true));

    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(no_flip_ra_hours(), 20.0));
    REQUIRE(wait_until([&] { return st->goto_count.load() > 0; }, 5s));
    st->reject_position_after_slew.store(true);
    std::string message;
    REQUIRE(advance_until(
        clock, [&] { return read_slewing(*driver, &message) == SlewingRead::Threw; }, std::chrono::milliseconds(250)));
    CHECK(message.find("Slew completion handling failed") != std::string::npos);
    CHECK(read_slewing(*driver) == SlewingRead::Threw);
    driver->set_connected(false);
}

TEST_CASE("Celestron async - AbortSlew clears a stored slew failure (#575)",
          "[celestron][telescope][async][slewfailure]") {
    auto st = make_handset();
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver =
        alpacacore::vendor::celestron::create_celestron_telescope(0, endpoint(server.port(), kUnansweredTimeoutMs));
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));

    st->reject_goto.store(true);
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(no_flip_ra_hours(), 20.0));
    REQUIRE(wait_until([&] { return read_slewing(*driver) == SlewingRead::Threw; }, 10s));

    REQUIRE_NOTHROW(driver->abort_slew());
    CHECK(read_slewing(*driver) == SlewingRead::False);
    driver->set_connected(false);
}

TEST_CASE("Celestron async - AbortSlew fences a pending GOTO", "[celestron][telescope][async][abort]") {
    auto st = make_handset();
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::celestron::create_celestron_telescope(0, endpoint(server.port()));
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));

    for (int i = 0; i < 50; ++i) {
        const int before = st->goto_count.load();
        REQUIRE_NOTHROW(driver->slew_to_coordinates_async(no_flip_ra_hours(), 20.0));
        REQUIRE_NOTHROW(driver->abort_slew());
        const int at_abort_return = st->goto_count.load();
        // Real time: the fake mount and the test's own polling run on the host clock, not the driver's task clock.
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
        INFO("iteration " << i << ", GOTO count before=" << before << " at abort return=" << at_abort_return
                          << " after=" << st->goto_count.load());
        CHECK(st->goto_count.load() == at_abort_return);
    }
    driver->set_connected(false);
}

// One motor leaves its rate 0 unanswered while the GOTO cancel and the other motor's stop are answered.
// Falsified by: util/park_slew.h stop_goto_and_axes() dropping `first_error = ex.what()`, (AbortSlew succeeds while one
// axis may still be moving).
TEST_CASE("Celestron AbortSlew - one axis that leaves its stop unanswered fails the AbortSlew",
          "[celestron][telescope][async][abort]") {
    const char motor = GENERATE(char{0x10}, char{0x11});
    CAPTURE(static_cast<int>(motor));
    std::atomic<bool> mute_motor{true};
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    st->goto_never_ends.store(true);
    alpacacore::test::FakeMountServer server([&, answer = st->responder()](const std::string& command) {
        const bool fixed_rate = command.size() >= 5 && command[0] == 'P' && (command[3] == 0x24 || command[3] == 0x25);
        return fixed_rate && command[2] == motor && mute_motor ? std::string{} : answer(command);
    });
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock, kUnansweredTimeoutMs);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(no_flip_ra_hours(), 20.0));
    REQUIRE(wait_until([&] { return st->goto_count.load() == 1; }, 5s));

    require_alpaca_error([&] { driver->abort_slew(); }, alpacacore::AlpacaError::DriverException);
    CHECK(st->cancel_goto_count.load() == 1);
    std::string message;
    CHECK(read_slewing(*driver, &message) == SlewingRead::Threw);
    CHECK(message.find("AbortSlew stop failed") != std::string::npos);
    mute_motor = false;
    CHECK_NOTHROW(driver->abort_slew());
    driver->set_connected(false);
}

TEST_CASE("Celestron AbortSlew - a stop failure still reaps the cancelled slew task",
          "[celestron][telescope][async][abort]") {
    auto st = make_handset();
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::celestron::create_celestron_telescope(0, endpoint(server.port()));
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    REQUIRE(server.drop_connections());
    require_alpaca_error([&] { driver->abort_slew(); }, alpacacore::AlpacaError::DriverException);

    REQUIRE_NOTHROW(driver->set_connected(false));
    REQUIRE_NOTHROW(driver->set_connected(true));
    const int before = st->goto_count.load();
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(no_flip_ra_hours(), 20.0));
    CHECK(wait_until([&] { return st->goto_count.load() > before; }, 5s));
    driver->set_connected(false);
}

namespace {

// These slot and lifecycle cases park at the present position. Select its permitted side at the current sidereal time.
void select_current_park_side(alpacacore::TelescopeDriver& driver, FakeCelestronHandset& handset) {
    const int side = driver.get_destination_side_of_pier(driver.get_right_ascension(), driver.get_declination());
    REQUIRE((side == 0 || side == 1));
    handset.pier_side = side == 0 ? 'W' : 'E';
}

void refuse_slot_threads(alpacacore::TelescopeDriver& driver) {
    alpacacore::vendor::celestron::nexstar_seams_for_testing(driver).slew_spawn.set(
        [](std::function<void()>) -> std::thread {
            throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
        });
}

// Starts a goto and lets it dispatch, then issues `second` while the slot's
// thread factory refuses (EAGAIN). The initiator has by then cancelled the
// goto body in flight, so nobody else will stop the mount: the refusal path
// has to cancel the GOTO itself and publish the AbortSlew state.
void refused_slot_start_stops_mount(const std::function<void(alpacacore::TelescopeDriver&)>& second,
                                    bool reject_stop = false) {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::celestron::create_celestron_telescope_with_site(
        0, endpoint(server.port(), reject_stop ? kUnansweredTimeoutMs : 1000), std::nullopt, std::nullopt, std::nullopt,
        std::nullopt, alpacacore::vendor::celestron::CelestronAlignmentSetting::Auto, clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));

    alpacacore::vendor::celestron::set_status_poll_paused_for_testing(*driver, true);
    driver->slew_to_coordinates_async(no_flip_ra_hours(), 20.0);
    REQUIRE(wait_until([&] { return st->goto_count.load() == 1; }, 5s));
    REQUIRE(driver->get_slewing());
    const int cancels_before = st->command_count('M');

    // Park samples the position on the wire. This handset now reports the GOTO target above, on its original
    // (non-flipping) side; the paused driver's coordinate getters can still serve the initial snapshot.
    st->reject_stop.store(reject_stop);
    refuse_slot_threads(*driver);
    require_alpaca_error([&] { second(*driver); }, alpacacore::AlpacaError::DriverException);

    CHECK(st->command_count('M') == cancels_before + 1);
    CHECK(st->goto_seen.load() == reject_stop);
    CHECK(read_slewing(*driver) == (reject_stop ? SlewingRead::True : SlewingRead::False));
    CHECK_FALSE(driver->get_at_park());
    CHECK_FALSE(driver->get_at_home());
    driver->set_connected(false);
}

// A refused start that replaced nothing in the slot must put back every field
// the initiator's locked block wrote, not only Slewing: a MoveAxis in motion
// stays reported as Slewing (no stop is sent, so the axis is still driven).
void refused_start_keeps_move_axis(const std::function<void(alpacacore::TelescopeDriver&)>& second, bool park = false) {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::celestron::create_celestron_telescope_with_site(
        0, endpoint(server.port()), std::nullopt, std::nullopt, std::nullopt, std::nullopt,
        alpacacore::vendor::celestron::CelestronAlignmentSetting::Auto, clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    driver->move_axis(0, 0.5);
    REQUIRE(read_slewing(*driver) == SlewingRead::True);
    const int cancels_before = st->command_count('M');
    const int passthrough_before = st->command_count('P');

    if (park) select_current_park_side(*driver, *st);
    refuse_slot_threads(*driver);
    require_alpaca_error([&] { second(*driver); }, alpacacore::AlpacaError::DriverException);

    CHECK(st->command_count('M') == cancels_before);  // nothing in the slot: nothing to cancel
    CHECK(st->command_count('P') == passthrough_before);
    CHECK(read_slewing(*driver) == SlewingRead::True);  // axis 0 is still driven
    // The jog keeps its 60 s limit, which stops it (#4014).
    CHECK(alpacacore::test::step_until(clock, [&] { return st->command_count('P') > passthrough_before; },
                                       {.step = 500ms, .limit = 62s}));
    driver->set_connected(false);
}

}  // namespace

namespace {

// A handset whose motions never end by themselves and whose GOTO reply can be lost, so only a stop ends the motion.
struct LostStopRig {
    alpacacore::test::FakeTaskClock clock;
    std::shared_ptr<FakeCelestronHandset> st = make_handset(clock);
    std::atomic<bool> lose_goto_reply{false};
    std::atomic<bool> refuse_goto{false};  // with the state's reject_goto: not the plain '#' of a taken GOTO
    std::atomic<int> lost_stops{0};        // the GOTO cancels that got no answer
    alpacacore::test::FakeMountServer server;
    std::unique_ptr<alpacacore::TelescopeDriver> driver;

    LostStopRig()
        : server([this, answer = st->responder()](const std::string& chunk) {
              if (chunk == "M" && st->reject_stop.load()) lost_stops.fetch_add(1);
              std::string reply = answer(chunk);
              const bool go_to = !chunk.empty() && (chunk[0] == 'R' || chunk[0] == 'r');
              if (go_to && lose_goto_reply.load()) return std::string();
              return go_to && refuse_goto.load() ? std::string("1#") : reply;
          }) {
        st->goto_never_ends.store(true);
        st->hold_home.store(true);
        REQUIRE(server.ok());
        driver = make_driver(server.port(), clock, kUnansweredTimeoutMs);
        REQUIRE(alpacacore::test::settle_connected(*driver, true, 10s));
    }
    ~LostStopRig() { driver->set_connected(false); }

    void start_goto() {
        driver->slew_to_coordinates_async(no_flip_ra_hours(), 20.0);
        REQUIRE(wait_until([&] { return st->goto_count.load() == 1; }, 5s));
    }
    void start_park() {
        driver->park();
        REQUIRE(wait_until([&] { return st->goto_count.load() == 1; }, 5s));
    }
    // The stops are lost during `fn` only, which must throw.
    void with_stops_lost(const std::function<void()>& fn) {
        st->reject_stop.store(true);
        const auto error = thrown_by(fn);
        st->reject_stop.store(false);
        REQUIRE(error);
    }
    // As with_stops_lost, for a failure that Slewing raises instead of the call.
    void until_failed_stop_is_stored() {
        REQUIRE(wait_until(
            [&] {
                std::string text;
                return read_slewing(*driver, &text) == SlewingRead::Threw &&
                       text.find("the mount may still be moving") != std::string::npos;
            },
            5s));
        st->reject_stop.store(false);
    }
};

}  // namespace

// #3921: a stop that fails has already ended the body, and with it the deadline, that would have stopped the mount.
// The link still works, so the driver sends the stops again by itself. 310 s is past every bound it has for a motion.
TEST_CASE("Celestron NexStar - a motion whose stop was lost gets another stop with no new command (#3921)",
          "[celestron][telescope][async][goto-safety]") {
    LostStopRig rig;
    auto& driver = *rig.driver;
    SECTION("AbortSlew of a GOTO") {
        rig.start_goto();
        rig.with_stops_lost([&] { driver.abort_slew(); });
    }
    SECTION("a second AbortSlew that fails too") {
        rig.start_goto();
        rig.with_stops_lost([&] { driver.abort_slew(); });
        rig.with_stops_lost([&] { driver.abort_slew(); });
    }
    SECTION("AbortSlew of a Park") {
        rig.start_park();
        rig.with_stops_lost([&] { driver.abort_slew(); });
    }
    SECTION("AbortSlew of a FindHome") {
        driver.find_home();
        rig.with_stops_lost([&] { driver.abort_slew(); });
    }
    SECTION("MoveAxis(axis, 0) of a GOTO") {
        rig.start_goto();
        rig.with_stops_lost([&] { driver.move_axis(0, 0.0); });
    }
    SECTION("Unpark during a Park") {
        rig.start_park();
        rig.with_stops_lost([&] { driver.unpark(); });
    }
    SECTION("a slew start refused by the system over a GOTO") {
        rig.start_goto();
        refuse_slot_threads(driver);
        rig.with_stops_lost([&] { driver.slew_to_coordinates_async(no_flip_ra_hours(), 25.0); });
    }
    SECTION("an async slew whose GOTO reply was lost") {
        rig.lose_goto_reply.store(true);
        rig.st->reject_stop.store(true);
        rig.start_goto();
        rig.until_failed_stop_is_stored();
    }
    SECTION("a blocking slew whose GOTO reply was lost") {
        rig.lose_goto_reply.store(true);
        rig.with_stops_lost([&] { driver.slew_to_coordinates(no_flip_ra_hours(), 20.0); });
    }
    SECTION("a Park whose GOTO reply was lost") {
        rig.lose_goto_reply.store(true);
        rig.st->reject_stop.store(true);
        rig.start_park();
        rig.until_failed_stop_is_stored();
    }
    SECTION("a FindHome whose start was not answered") {
        rig.st->reject_level_start.store(true);
        rig.with_stops_lost([&] { driver.find_home(); });
    }
    SECTION("a FindHome whose completion reads fail") {
        driver.find_home();
        rig.st->reject_stop.store(true);
        rig.st->invalid_home_status.store(true);
        // Slewing raises the link fault of the failed reads first (#4146), so the lost stop shows on the wire only.
        REQUIRE(advance_until(rig.clock, [&] { return read_slewing(driver) == SlewingRead::Threw; }));
        REQUIRE(wait_until([&] { return rig.lost_stops.load() >= 1; }, 5s));
        rig.st->reject_stop.store(false);
        rig.st->invalid_home_status.store(false);
    }
    REQUIRE(rig.st->cancel_goto_count.load() == 0);
    CHECK(read_slewing(driver) != SlewingRead::False);  // nothing stopped the mount yet

    alpacacore::test::advance_polling(rig.clock, 310s);
    CHECK(rig.st->cancel_goto_count.load() >= 1);
}

// #3921: the failure stays readable after the resent stop worked, and the next AbortSlew clears it.
TEST_CASE("Celestron AbortSlew - a failed stop is still reported after the resent one stopped the mount (#3921)",
          "[celestron][telescope][async][goto-safety]") {
    LostStopRig rig;
    const bool home = GENERATE(false, true);
    CAPTURE(home);
    if (home) {
        rig.driver->find_home();
    } else {
        rig.start_goto();
    }
    rig.with_stops_lost([&] { rig.driver->abort_slew(); });
    REQUIRE(advance_until(rig.clock, [&] { return rig.st->cancel_goto_count.load() >= 1; }));
    rig.st->goto_never_ends.store(false);  // that stop ended it
    const auto stopped_at = rig.clock.now();
    REQUIRE(advance_until(rig.clock, [&] { return rig.clock.now() - stopped_at >= 10s; }));
    std::string message;
    CHECK(read_slewing(*rig.driver, &message) == SlewingRead::Threw);
    CHECK(message.find("AbortSlew stop failed") != std::string::npos);
    CHECK(message.find(alpacacore::util::kStopNotVerifiedText) == std::string::npos);
    CHECK(rig.st->cancel_goto_count.load() == 1);  // verified after one: no more stops
    REQUIRE_NOTHROW(rig.driver->abort_slew());
    CHECK(read_slewing(*rig.driver) == SlewingRead::False);
}

// #3921: three lost stops prove nothing about the mount, even one that reads still.
TEST_CASE("Celestron AbortSlew - three lost stops are reported as not verified (#3921)",
          "[celestron][telescope][async][goto-safety]") {
    LostStopRig rig;
    rig.start_goto();
    rig.st->reject_stop.store(true);
    REQUIRE_THROWS_AS(rig.driver->abort_slew(), alpacacore::AlpacaException);
    rig.st->goto_never_ends.store(false);
    std::string message;
    REQUIRE(advance_until(rig.clock, [&] {
        return read_slewing(*rig.driver, &message) == SlewingRead::Threw &&
               message.find(alpacacore::util::kStopNotVerifiedText) != std::string::npos;
    }));
    CHECK(message.find("AbortSlew stop failed") != std::string::npos);
    CHECK(rig.st->command_count('M') == 3);
}

// #3921: the resent stop ends the jog in the lease book too (#2856). An expired lease would otherwise send a
// MoveAxis(axis, 0), which clears the failure Slewing has to report.
TEST_CASE("Celestron AbortSlew - the resent stop of a MoveAxis ends it in the lease book (#3921)",
          "[celestron][telescope][async][goto-safety][move-axis-lease]") {
    LostStopRig rig;
    auto& book = rig.driver->move_axis_leases();
    for (const int axis : {0, 1}) {
        rig.driver->move_axis(axis, 1.0);
        book.note_move_axis("client-1", axis, 1.0, Clock::now(), book.generation());  // as the moveaxis route notes it
    }
    rig.with_stops_lost([&] { rig.driver->abort_slew(); });
    REQUIRE(book.move_axis_running());
    REQUIRE(advance_until(rig.clock, [&] { return rig.st->cancel_goto_count.load() >= 1; }));
    const auto stopped_at = rig.clock.now();
    REQUIRE(advance_until(rig.clock, [&] { return rig.clock.now() - stopped_at >= 10s; }));
    REQUIRE(read_slewing(*rig.driver) == SlewingRead::Threw);
    CHECK_FALSE(book.move_axis_running());
}

// #3921: a new motion command after the failed stop owns the mount, so no resent stop may cut it short.
TEST_CASE("Celestron AbortSlew - a new command ends the resends of a failed stop (#3921)",
          "[celestron][telescope][async][goto-safety]") {
    LostStopRig rig;
    rig.start_goto();
    rig.with_stops_lost([&] { rig.driver->abort_slew(); });
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(no_flip_ra_hours(), 25.0));
    REQUIRE(wait_until([&] { return rig.st->goto_count.load() == 2; }, 5s));
    const int stops = rig.st->command_count('M');
    alpacacore::test::advance_polling(rig.clock, 20s);
    CHECK(rig.st->command_count('M') == stops);
    CHECK(read_slewing(*rig.driver) == SlewingRead::True);
}

TEST_CASE("Celestron slot - a refused goto start keeps a MoveAxis in motion reported",
          "[celestron][telescope][async][slot]") {
    refused_start_keeps_move_axis(
        [](alpacacore::TelescopeDriver& d) { d.slew_to_coordinates_async(no_flip_ra_hours(), 25.0); });
}

TEST_CASE("Celestron slot - a refused park start keeps a MoveAxis in motion reported",
          "[celestron][telescope][async][slot]") {
    refused_start_keeps_move_axis([](alpacacore::TelescopeDriver& d) { d.park(); }, true);
}

TEST_CASE("Celestron slot - a refused park start keeps AtHome after FindHome", "[celestron][telescope][async][slot]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::celestron::create_celestron_telescope_with_site(
        0, endpoint(server.port()), std::nullopt, std::nullopt, std::nullopt, std::nullopt,
        alpacacore::vendor::celestron::CelestronAlignmentSetting::Auto, clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    alpacacore::vendor::celestron::set_status_poll_paused_for_testing(*driver, true);  // no tick of its own overlaps
    driver->find_home();
    REQUIRE(
        alpacacore::vendor::celestron::poll_status_now_for_testing(*driver));  // the status poll completes the homing
    REQUIRE(read_slewing(*driver) == SlewingRead::False);
    REQUIRE(driver->get_at_home());

    refuse_slot_threads(*driver);
    select_current_park_side(*driver, *st);
    require_alpaca_error([&] { driver->park(); }, alpacacore::AlpacaError::DriverException);

    CHECK(driver->get_at_home());
    CHECK_FALSE(driver->get_at_park());
    driver->set_connected(false);
}

TEST_CASE("Celestron slot - a refused goto start stops the mount when it replaced a goto",
          "[celestron][telescope][async][slot]") {
    refused_slot_start_stops_mount(
        [](alpacacore::TelescopeDriver& d) { d.slew_to_coordinates_async(no_flip_ra_hours(), 25.0); });
}

TEST_CASE("Celestron slot - a refused worker whose stop went unanswered keeps reporting the previous GOTO",
          "[celestron][telescope][async][slot]") {
    refused_slot_start_stops_mount(
        [](alpacacore::TelescopeDriver& d) { d.slew_to_coordinates_async(no_flip_ra_hours(), 25.0); }, true);
}

TEST_CASE("Celestron slot - a refused park start stops the mount when it replaced a goto",
          "[celestron][telescope][async][slot]") {
    refused_slot_start_stops_mount([](alpacacore::TelescopeDriver& d) { d.park(); });
}

TEST_CASE("Celestron slot - a refused goto start on an idle mount cancels nothing",
          "[celestron][telescope][async][slot]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::celestron::create_celestron_telescope_with_site(
        0, endpoint(server.port()), std::nullopt, std::nullopt, std::nullopt, std::nullopt,
        alpacacore::vendor::celestron::CelestronAlignmentSetting::Auto, clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    const int cancels_before = st->command_count('M');

    refuse_slot_threads(*driver);
    require_alpaca_error([&] { driver->slew_to_coordinates_async(no_flip_ra_hours(), 20.0); },
                         alpacacore::AlpacaError::DriverException);
    select_current_park_side(*driver, *st);
    require_alpaca_error([&] { driver->park(); }, alpacacore::AlpacaError::DriverException);

    CHECK(st->command_count('M') == cancels_before);  // nothing was in flight: nothing to stop
    CHECK(st->goto_count.load() == 0);
    CHECK(read_slewing(*driver) == SlewingRead::False);
    CHECK_FALSE(driver->get_at_park());
    driver->set_connected(false);
}

TEST_CASE("Celestron async - MoveAxis owns motion after superseding an async slew",
          "[celestron][telescope][async][ownership]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::celestron::create_celestron_telescope_with_site(
        0, endpoint(server.port()), std::nullopt, std::nullopt, std::nullopt, std::nullopt,
        alpacacore::vendor::celestron::CelestronAlignmentSetting::Auto, clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    driver->set_tracking(true);

    const int before = st->goto_count.load();
    driver->slew_to_coordinates_async(no_flip_ra_hours(), 20.0);
    REQUIRE(wait_until([&] { return st->goto_count.load() > before; }, 3s));
    driver->move_axis(0, 0.5);
    const int tracking_writes_after_move = st->command_count('T');
    // Virtual time past the superseded slew task's longest wait; a stray tracking write would show.
    clock.advance(std::chrono::milliseconds(1700));
    clock.wait_for_woken_settled(std::chrono::seconds(2));

    CHECK(st->command_count('T') == tracking_writes_after_move);
    driver->set_connected(false);
}

TEST_CASE("Celestron sync - a blocking slew reaps a prior async slew task",
          "[celestron][telescope][async][ownership]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::celestron::create_celestron_telescope_with_site(
        0, endpoint(server.port()), std::nullopt, std::nullopt, std::nullopt, std::nullopt,
        alpacacore::vendor::celestron::CelestronAlignmentSetting::Auto, clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    driver->set_tracking(true);
    const int tracking_writes_before = st->command_count('T');

    const int before = st->goto_count.load();
    driver->slew_to_coordinates_async(no_flip_ra_hours(), 20.0);
    REQUIRE(wait_until([&] { return st->goto_count.load() > before; }, 3s));
    std::atomic<bool> sync_done{false};
    std::optional<std::string> sync_error;
    std::thread syncer([&] {
        sync_error = thrown_by([&] { driver->slew_to_coordinates(no_flip_ra_hours(), 22.0); });
        sync_done.store(true);
    });
    // #2518: the blocking slew's own GOTO reaching the fake proves it claimed the slot. Before that, virtual time
    // could let the async body land and restore tracking first, a legal order that writes a second T.
    const bool claimed = wait_until([&] { return st->goto_count.load() > before + 1; }, 3s);
    const bool finished = advance_until(clock, [&] { return sync_done.load(); });
    syncer.join();
    INFO("syncer threw: " << sync_error.value_or(""));
    REQUIRE_FALSE(sync_error.has_value());
    REQUIRE(claimed);
    REQUIRE(finished);
    const int tracking_writes_after_sync = st->command_count('T');
    // Virtual time past any stray tail of the reaped task.
    clock.advance(std::chrono::milliseconds(200));
    clock.wait_for_woken_settled(std::chrono::seconds(2));

    CHECK(tracking_writes_after_sync == tracking_writes_before + 1);
    CHECK(st->command_count('T') == tracking_writes_after_sync);
    driver->set_connected(false);
}

TEST_CASE("Celestron blocking GOTO - MoveAxis between the landing samples keeps the new axis owner",
          "[celestron][telescope][ownership][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, 5s));
    alpacacore::vendor::celestron::set_status_poll_paused_for_testing(*driver, true);
    const int before = st->position_reads.load();
    const int tracking = st->command_count('T');
    bool took_over = false;
    const auto take_over = [&] {
        took_over = true;
        driver->move_axis(0, 0.5);
    };
    const bool final_sample = GENERATE(false, true);
    namespace cel = alpacacore::vendor::celestron;
    if (final_sample) {
        cel::nexstar_seams_for_testing(*driver).slewing_read.set([&](cel::SlewingReadStep step) {
            if (step != cel::SlewingReadStep::BlockingLanding) return;
            take_over();
        });
    } else {
        clock.set_before_sleep([&] {
            // The wire poll first takes a position, then the landing gate takes the first of its own samples.
            if (!took_over && st->position_reads.load() >= before + 2 && !st->goto_in_progress()) take_over();
        });
    }
    require_alpaca_error(
        [&] {
            run_virtual(
                clock, [&] { driver->slew_to_coordinates(no_flip_ra_hours(), 20.0); },
                [&] { return st->goto_count.load() == 1; });
        },
        alpacacore::AlpacaError::InvalidOperation);
    clock.set_before_sleep(nullptr);
    cel::nexstar_seams_for_testing(*driver).slewing_read.set(nullptr);
    CHECK(took_over);
    CHECK(st->command_count('T') == tracking);
    CHECK(driver->get_slewing());
    driver->move_axis(0, 0.0);
    CHECK_FALSE(driver->get_slewing());
    driver->set_connected(false);
}

TEST_CASE("Celestron PulseGuide - overlapping axes keep independent pulse chains",
          "[celestron][telescope][pulseguiding][ownership]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::celestron::create_celestron_telescope_with_site(
        0, endpoint(server.port()), std::nullopt, std::nullopt, std::nullopt, std::nullopt,
        alpacacore::vendor::celestron::CelestronAlignmentSetting::Auto, clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    REQUIRE(driver->get_can_pulse_guide());

    const int ra_before = st->guide_command_count(0);
    const int dec_before = st->guide_command_count(1);
    const double ra_start = driver->get_right_ascension();
    const double ra_delta = driver->get_guide_rate().ra * 8.0 / 15.0;
    // The poll body may still be inside a tick: count it parked, or its later parking is taken for a pulse chain.
    REQUIRE(clock.wait_for_waiters(1, 5s));
    const auto parked_before = clock.waiter_count();
    driver->pulse_guide(2, 8000);  // East: RA chain continues beyond the 2.55 s hardware limit.
    driver->pulse_guide(0, 3500);  // North: must not cancel RA's remaining chunks.
    // Both chains must be parked on the clock before it moves: the pulses end on virtual time since their start, so
    // a clock that runs ahead of a chain still on the socket ends them before the checks below.
    REQUIRE(wait_until([&] { return clock.waiter_count() >= parked_before + 2; }, 5s));

    REQUIRE(advance_until(
        clock, [&] { return st->guide_command_count(0) >= ra_before + 2; }, std::chrono::milliseconds(250)));
    REQUIRE(st->guide_command_count(1) >= dec_before + 1);
    clock.advance(std::chrono::milliseconds(2500));
    clock.wait_for_woken_settled(std::chrono::seconds(2));
    CHECK(driver->get_is_pulse_guiding());  // DEC expired; the longer RA pulse is still active.
    CHECK(std::abs(driver->get_right_ascension() - (ra_start + ra_delta)) < 1e-5);
    driver->set_connected(false);
}

TEST_CASE("Celestron MoveAxis - a jog on one axis preserves the other axis pulse chain",
          "[celestron][telescope][pulseguiding][ownership]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::celestron::create_celestron_telescope_with_site(
        0, endpoint(server.port()), std::nullopt, std::nullopt, std::nullopt, std::nullopt,
        alpacacore::vendor::celestron::CelestronAlignmentSetting::Auto, clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    REQUIRE(driver->get_can_pulse_guide());

    const int ra_before = st->guide_command_count(0);
    REQUIRE(clock.wait_for_waiters(1, 5s));  // the poll body, as above
    const auto parked_before = clock.waiter_count();
    driver->pulse_guide(2, 6000);  // RA pulse is still chaining after its first hardware chunk.
    driver->move_axis(1, 0.0);     // A Dec-axis stop must not cancel the RA pulse.
    REQUIRE(wait_until([&] { return clock.waiter_count() >= parked_before + 1; }, 5s));  // as above

    CHECK(advance_until(
        clock, [&] { return st->guide_command_count(0) >= ra_before + 2; }, std::chrono::milliseconds(250)));
    driver->set_connected(false);
}

TEST_CASE("Celestron AbortSlew - stops each active pulse chain before returning",
          "[celestron][telescope][pulseguiding][abort]") {
    for (const int direction : {0, 2}) {
        alpacacore::test::FakeTaskClock clock;
        auto st = make_handset();
        alpacacore::test::FakeMountServer server(st->responder());
        REQUIRE(server.ok());
        auto driver = alpacacore::vendor::celestron::create_celestron_telescope_with_site(
            0, endpoint(server.port()), std::nullopt, std::nullopt, std::nullopt, std::nullopt,
            alpacacore::vendor::celestron::CelestronAlignmentSetting::Auto, clock);
        REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
        REQUIRE(driver->get_can_pulse_guide());

        const int axis = direction == 0 ? 1 : 0;
        const int before = st->guide_command_count(axis);
        driver->pulse_guide(direction, 6000);
        REQUIRE(st->guide_command_count(axis) > before);
        REQUIRE(driver->get_is_pulse_guiding());
        REQUIRE_NOTHROW(driver->abort_slew());
        const int stopped_count = st->guide_command_count(axis);
        CHECK_FALSE(driver->get_is_pulse_guiding());
        clock.advance(std::chrono::milliseconds(2700));
        CHECK(clock.wait_for_woken_settled(std::chrono::seconds(2)));
        CHECK(st->guide_command_count(axis) == stopped_count);
        driver->set_connected(false);
    }
}

TEST_CASE("Celestron PulseGuide - an expired unpolled opposite-axis pulse does not disable the hold",
          "[celestron][telescope][pulseguiding][ownership]") {
    for (const auto& [first_direction, second_direction, is_ra] : {std::tuple{2, 0, true}, std::tuple{0, 2, false}}) {
        alpacacore::test::FakeTaskClock clock;
        auto st = make_handset();
        alpacacore::test::FakeMountServer server(st->responder());
        REQUIRE(server.ok());
        auto driver = alpacacore::vendor::celestron::create_celestron_telescope_with_site(
            0, endpoint(server.port()), std::nullopt, std::nullopt, std::nullopt, std::nullopt,
            alpacacore::vendor::celestron::CelestronAlignmentSetting::Auto, clock);
        REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
        REQUIRE(driver->get_can_pulse_guide());

        driver->pulse_guide(first_direction, 500);
        // Past the 500 ms pulse plus the driver's 1 s completion delay, so the
        // first pulse has expired. Do not poll IsPulseGuiding.
        clock.advance(std::chrono::milliseconds(1700));
        CHECK(clock.wait_for_woken_settled(std::chrono::seconds(2)));
        // The first read after a pulse returns its one-shot readback correction;
        // take it now so `held` below compares hold against hold.
        (void)(is_ra ? driver->get_right_ascension() : driver->get_declination());
        driver->pulse_guide(second_direction, 1500);
        const double held = is_ra ? driver->get_right_ascension() : driver->get_declination();
        st->set_position("13AB0500,21000500#");
        clock.advance(std::chrono::milliseconds(2100));  // Poll ticks may now publish the shifted position.
        CHECK(clock.wait_for_woken_settled(std::chrono::seconds(2)));

        const double during = is_ra ? driver->get_right_ascension() : driver->get_declination();
        CHECK(std::abs(during - held) < 1e-5);
        driver->set_connected(false);
    }
}

TEST_CASE("Celestron pulse state refuses a latched link fault and recovers",
          "[celestron][telescope][link][pulseguiding]") {
    const bool guiding = GENERATE(false, true);
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock, kUnansweredTimeoutMs);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    REQUIRE_NOTHROW(driver->set_tracking(true));
    if (guiding) REQUIRE_NOTHROW(driver->pulse_guide(0, 25000));
    REQUIRE(driver->get_is_pulse_guiding() == guiding);
    const double altitude = driver->get_altitude();
    // The status poll reads the mount (the getters serve its frame): pause its own ticks and drive it.
    alpacacore::vendor::celestron::set_status_poll_paused_for_testing(*driver, true);
    st->silent.store(true);
    for (int i = 0; i < 3; ++i) {
        alpacacore::vendor::celestron::poll_status_now_for_testing(*driver);
    }
    REQUIRE(driver->get_connected());
    const auto fault = driver->get_link_fault();
    REQUIRE_FALSE(fault.empty());
    const int requests = st->requests.load();
    try {
        (void)driver->get_is_pulse_guiding();
        FAIL("A faulted link must not answer from pulse timers");
    } catch (const alpacacore::AlpacaException& e) {
        CHECK(e.error_code() == alpacacore::AlpacaError::DriverException);
        CHECK(std::string(e.what()) == "Celestron mount communications compromised: " + fault);
    }
    // Active guides have an independent hardware-chunk worker; only idle has no background wire traffic.
    if (!guiding) CHECK(st->requests.load() == requests);
    st->silent.store(false);
    alpacacore::vendor::celestron::poll_status_now_for_testing(*driver);
    CHECK(driver->get_altitude() == altitude);
    CHECK(driver->get_link_fault().empty());
    driver->abort_slew();
    CHECK_FALSE(driver->get_is_pulse_guiding());
    driver->set_connected(false);
}

TEST_CASE("Celestron commanded state refuses a latched fault while safety stops still reach the handset",
          "[celestron][telescope][link]") {
    const bool moving = GENERATE(false, true);
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock, kUnansweredTimeoutMs);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    driver->set_tracking(true);
    driver->set_utc_date(std::chrono::system_clock::now());  // UTCDate is not served before the clock is set
    const std::vector<std::pair<const char*, std::function<void()>>> reads{
        {"AtHome", [&] { (void)driver->get_at_home(); }},
        {"AtPark", [&] { (void)driver->get_at_park(); }},
        {"Slewing", [&] { (void)driver->get_slewing(); }},
        {"Tracking", [&] { (void)driver->get_tracking(); }},
        {"DeclinationRate", [&] { (void)driver->get_declination_rate(); }},
        {"RightAscensionRate", [&] { (void)driver->get_right_ascension_rate(); }},
        {"TrackingRate", [&] { (void)driver->get_tracking_rate(); }},
        {"GuideRate", [&] { (void)driver->get_guide_rate(); }},
        {"SideOfPier", [&] { (void)driver->get_side_of_pier(); }},
        {"DestinationSideOfPier", [&] { (void)driver->get_destination_side_of_pier(5.0, 20.0); }},
        {"SiteLatitude", [&] { (void)driver->get_site_latitude(); }},
        {"SiteLongitude", [&] { (void)driver->get_site_longitude(); }},
        {"SiderealTime", [&] { (void)driver->get_sidereal_time(); }},
        {"UTCDate", [&] { (void)driver->get_utc_date(); }},
    };
    for (const auto& [name, read] : reads) {
        INFO(name);
        REQUIRE_NOTHROW(read());
    }
    if (moving) driver->move_axis(1, 0.01);
    REQUIRE(driver->get_slewing() == moving);
    (void)driver->get_altitude();
    alpacacore::vendor::celestron::set_status_poll_paused_for_testing(*driver, true);
    st->silent.store(true);
    for (int i = 0; i < 3; ++i) {
        alpacacore::vendor::celestron::poll_status_now_for_testing(*driver);
    }
    const auto fault = driver->get_link_fault();
    REQUIRE_FALSE(fault.empty());
    const int requests = st->requests.load();
    for (const auto& [name, read] : reads) {
        INFO(name);
        try {
            read();
            CHECK(false);
        } catch (const alpacacore::AlpacaException& e) {
            CHECK(e.error_code() == alpacacore::AlpacaError::DriverException);
            CHECK(std::string(e.what()) == "Celestron mount communications compromised: " + fault);
        }
    }
    CHECK(st->requests.load() == requests);
    // A Sync reads the position from the mount: its failed read reports the latched fault, not the timeout.
    try {
        driver->sync_to_coordinates(5.0, 20.0);
        CHECK(false);
    } catch (const alpacacore::AlpacaException& e) {
        CHECK(e.error_code() == alpacacore::AlpacaError::DriverException);
        CHECK(std::string(e.what()) == "Celestron mount communications compromised: " + driver->get_link_fault());
    }
    CHECK(driver->get_connected());
    CHECK(driver->get_can_pulse_guide());
    CHECK_FALSE(driver->get_name().empty());
    for (const auto& value : driver->get_device_state()) {
        CHECK(value.name == "TimeStamp");
    }
    st->silent.store(false);  // replies work again, but no status poll has cleared the latch
    const int before_stop = st->command_count('P');
    REQUIRE_NOTHROW(driver->move_axis(1, 0.0));
    CHECK(st->command_count('P') > before_stop);
    const int before_abort = st->command_count('P');
    REQUIRE_NOTHROW(driver->abort_slew());
    CHECK(st->command_count('P') > before_abort);
    CHECK(driver->get_link_fault() == fault);
    alpacacore::vendor::celestron::poll_status_now_for_testing(*driver);
    CHECK(driver->get_link_fault().empty());
    for (const auto& [name, read] : reads) {
        INFO(name);
        CHECK_NOTHROW(read());
    }
    driver->set_connected(false);
}

TEST_CASE("Celestron position - stale cache faults after repeated failed polls and recovers",
          "[celestron][telescope][link]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset();
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::celestron::create_celestron_telescope_with_site(
        0, endpoint(server.port(), kUnansweredTimeoutMs), std::nullopt, std::nullopt, std::nullopt, std::nullopt,
        alpacacore::vendor::celestron::CelestronAlignmentSetting::Auto, clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    // The status poll reads the mount (the getters serve its frame): pause its own ticks and drive it.
    alpacacore::vendor::celestron::set_status_poll_paused_for_testing(*driver, true);
    const double ra = driver->get_right_ascension();
    st->silent.store(true);

    // Two failed polls: the last good frame is still served and no fault is latched.
    for (int i = 0; i < 2; ++i) {
        alpacacore::vendor::celestron::poll_status_now_for_testing(*driver);
        CHECK(std::abs(driver->get_right_ascension() - ra) < 1e-6);
        CHECK(driver->get_link_fault().empty());
    }
    // The third latches the fault: the frame is no longer served.
    alpacacore::vendor::celestron::poll_status_now_for_testing(*driver);
    std::string last_error;
    try {
        (void)driver->get_right_ascension();
        FAIL("stale position must not be served after a failed mount read");
    } catch (const alpacacore::AlpacaException& e) {
        CHECK(e.error_code() == alpacacore::AlpacaError::DriverException);
        last_error = e.what();
    }
    CHECK(driver->get_connected());
    CHECK(last_error.find("communications compromised") != std::string::npos);
    CHECK_FALSE(driver->get_link_fault().empty());  // surfaced to the management listing

    try {
        (void)driver->get_altitude();
        FAIL("a faulted link must refuse the alt/az read too");
    } catch (const alpacacore::AlpacaException& e) {
        CHECK(e.error_code() == alpacacore::AlpacaError::DriverException);
    }
    st->silent.store(false);
    alpacacore::vendor::celestron::poll_status_now_for_testing(*driver);
    CHECK(std::abs(driver->get_right_ascension() - ra) < 1e-6);
    CHECK(driver->get_link_fault().empty());

    // One failed poll after the recovery starts the count again: no fault, the frame is served.
    st->silent.store(true);
    alpacacore::vendor::celestron::poll_status_now_for_testing(*driver);
    CHECK(driver->get_link_fault().empty());
    CHECK(std::abs(driver->get_right_ascension() - ra) < 1e-6);
    st->silent.store(false);
    driver->set_connected(false);
}

TEST_CASE("Celestron tracking - mode follows mount geometry and site hemisphere", "[celestron][telescope][tracking]") {
    struct Expected {
        unsigned char model_id;
        unsigned char firmware_major;
        unsigned char firmware_minor;
        double latitude;
        alpacacore::AlignmentMode alignment;
        unsigned char tracking_mode;
    };
    for (const auto& expected : {Expected{24, 5, 35, 41.3, alpacacore::AlignmentMode::GermanPolar, 2},
                                 Expected{24, 5, 35, -41.3, alpacacore::AlignmentMode::GermanPolar, 3},
                                 Expected{9, 5, 35, -41.3, alpacacore::AlignmentMode::AltAz, 1},
                                 Expected{6, 3, 3, 41.3, alpacacore::AlignmentMode::GermanPolar, 1},
                                 Expected{6, 3, 3, -41.3, alpacacore::AlignmentMode::GermanPolar, 2}}) {
        auto st = make_handset();
        st->model_id.store(expected.model_id);
        st->firmware_major.store(expected.firmware_major);
        st->firmware_minor.store(expected.firmware_minor);
        alpacacore::test::FakeMountServer server(st->responder());
        REQUIRE(server.ok());
        auto driver = alpacacore::vendor::celestron::create_celestron_telescope(0, endpoint(server.port()));
        REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
        driver->set_site_latitude(expected.latitude);
        driver->set_site_longitude(174.8);
        CHECK(driver->get_alignment_mode() == expected.alignment);
        driver->set_tracking(true);

        const auto commands = [&] {
            std::lock_guard<std::mutex> lock(st->command_mutex);
            return st->commands;
        }();
        const auto tracking = std::find_if(commands.rbegin(), commands.rend(), [](const std::string& command) {
            return command.size() >= 2 && command[0] == 'T';
        });
        REQUIRE(tracking != commands.rend());
        CHECK(static_cast<unsigned char>((*tracking)[1]) == expected.tracking_mode);
        driver->set_connected(false);
    }

    auto st = make_handset();
    st->model_id.store(0xff);  // unknown model has no trustworthy alignment-mode mapping
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::celestron::create_celestron_telescope(0, endpoint(server.port()));
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    CHECK(driver->get_name() == "Celestron NexStar Telescope");  // decision 0024: never "Celestron Mount"
    require_alpaca_error([&] { (void)driver->get_alignment_mode(); }, alpacacore::AlpacaError::DriverException);
    require_alpaca_error([&] { driver->set_tracking(true); }, alpacacore::AlpacaError::DriverException);
    driver->set_connected(false);
}

TEST_CASE("Celestron catalog - the NexStar factory applies optics and AltAz geometry", "[celestron][catalog]") {
    using namespace alpacacore::catalog;
    auto handset = make_handset();
    handset->model_id.store(9);  // CPC fork
    alpacacore::test::FakeMountServer server(handset->responder());
    REQUIRE(server.ok());
    DeviceCatalog catalog;
    register_builtin_schemas(catalog);
    register_builtin_factories(catalog);
    const DeviceKey key{"celestron", alpacacore::DeviceType::Telescope};
    DeviceConfig config;
    config.set("connectionType", std::string{"network"});
    config.set("host", std::string{"127.0.0.1"});
    config.set("tcpPort", static_cast<std::int64_t>(server.port()));
    config.set("alignmentMode", std::string{"altaz"});
    config.set("apertureDiameter", 0.2);
    config.set("focalLength", 2.0);
    config.set("siteElevation", 175.0);
    const auto normalized = catalog.normalize(key, config, Source::Api);
    REQUIRE_FALSE(normalized.rejection.has_value());

    auto device = catalog.create(key, normalized.config, 0);
    auto* telescope = dynamic_cast<alpacacore::TelescopeDriver*>(device.get());
    REQUIRE(telescope != nullptr);
    telescope->set_connected(true);

    CHECK(telescope->get_alignment_mode() == alpacacore::AlignmentMode::AltAz);
    CHECK(telescope->get_aperture_diameter() == 0.2);
    CHECK(telescope->get_focal_length() == 2.0);
    CHECK(telescope->get_site_elevation() == 175.0);
}

TEST_CASE("Celestron tracking - a configured alignment mode overrides the nominal fork geometry (#860)",
          "[celestron][telescope][tracking]") {
    using alpacacore::vendor::celestron::CelestronAlignmentSetting;
    struct Expected {
        unsigned char model_id;
        CelestronAlignmentSetting setting;
        double latitude;
        alpacacore::AlignmentMode alignment;
        unsigned char tracking_mode;
    };
    // 9 = CPC and 22 = NexStar Evolution (forks); 24 = CGX-L (German equatorial).
    for (const auto& expected :
         {Expected{9, CelestronAlignmentSetting::Equatorial, 41.3, alpacacore::AlignmentMode::Polar, 2},
          Expected{22, CelestronAlignmentSetting::Equatorial, -41.3, alpacacore::AlignmentMode::Polar, 3},
          Expected{9, CelestronAlignmentSetting::AltAz, 41.3, alpacacore::AlignmentMode::AltAz, 1},
          Expected{9, CelestronAlignmentSetting::Auto, 41.3, alpacacore::AlignmentMode::AltAz, 1},
          Expected{24, CelestronAlignmentSetting::AltAz, 41.3, alpacacore::AlignmentMode::GermanPolar, 2}}) {
        auto st = make_handset();
        st->model_id.store(expected.model_id);
        alpacacore::test::FakeMountServer server(st->responder());
        REQUIRE(server.ok());
        auto driver = alpacacore::vendor::celestron::create_celestron_telescope_with_site(
            0, endpoint(server.port()), std::nullopt, std::nullopt, std::nullopt, std::nullopt, expected.setting);
        REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
        driver->set_site_latitude(expected.latitude);
        driver->set_site_longitude(174.8);
        CHECK(driver->get_alignment_mode() == expected.alignment);
        driver->set_tracking(true);

        const auto commands = [&] {
            std::lock_guard<std::mutex> lock(st->command_mutex);
            return st->commands;
        }();
        const auto tracking = std::find_if(commands.rbegin(), commands.rend(), [](const std::string& command) {
            return command.size() >= 2 && command[0] == 'T';
        });
        REQUIRE(tracking != commands.rend());
        CHECK(static_cast<unsigned char>((*tracking)[1]) == expected.tracking_mode);
        driver->set_connected(false);
    }
}

TEST_CASE("Celestron PulseGuide - an operation that reaps the pulse clears IsPulseGuiding (#831)",
          "[celestron][telescope][pulseguiding][reap]") {
    enum class Op { SlewToCoordinates, SlewToCoordinatesAsync, FindHome, Park };
    for (const Op op : {Op::SlewToCoordinates, Op::SlewToCoordinatesAsync, Op::FindHome, Op::Park}) {
        alpacacore::test::FakeTaskClock clock;
        auto st = make_handset(clock);
        alpacacore::test::FakeMountServer server(st->responder());
        REQUIRE(server.ok());
        auto driver = make_driver(server.port(), clock);
        REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
        REQUIRE(driver->get_can_pulse_guide());

        // The longest pulse the driver takes; it outlasts the sync slew, so only the reap can clear it.
        driver->pulse_guide(0, 25500);
        REQUIRE(driver->get_is_pulse_guiding());
        switch (op) {
            case Op::SlewToCoordinates:
                run_virtual(
                    clock, [&] { driver->slew_to_coordinates(no_flip_ra_hours(), 20.0); },
                    [&] { return st->goto_count.load() >= 1; });  // the pulse is reaped, the GOTO is out
                break;
            case Op::SlewToCoordinatesAsync:
                driver->slew_to_coordinates_async(no_flip_ra_hours(), 20.0);
                break;
            case Op::FindHome:
                driver->find_home();
                break;
            case Op::Park:
                select_current_park_side(*driver, *st);
                driver->park();
                break;
        }
        INFO("op " << static_cast<int>(op));
        CHECK_FALSE(driver->get_is_pulse_guiding());
        // The async slew, FindHome and park run on the task clock: step them out before the disconnect joins them.
        REQUIRE(advance_until(clock, [&] { return !driver->get_slewing(); }));
        driver->set_connected(false);
    }
}

// A reaper cancels the parked task and wakes it. A task that has checked its
// stop reason but not yet blocked must not miss that, or it sleeps until the
// next advance() and holds up the reaper's join. The pulse body waits through
// the AsyncOperation slot, which checks and blocks under the slot mutex that
// cancel() takes. FakeTaskClock's before_block hook holds the first parked
// task in exactly that window while the reaper runs (same shape as the
// Sky-Watcher case, #743).
TEST_CASE("Celestron async - a reaper's cancel is not lost between a parked task's check and its block",
          "[celestron][telescope][async][pulseguiding]") {
    std::atomic<bool> at_window{false};
    std::atomic<int> fired{0};
    std::atomic<std::thread::id> pulse_thread{};  // the first pulse body's thread; outlives the driver
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset();
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::celestron::create_celestron_telescope_with_site(
        0, endpoint(server.port()), std::nullopt, std::nullopt, std::nullopt, std::nullopt,
        alpacacore::vendor::celestron::CelestronAlignmentSetting::Auto, clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));

    // The status poll (util::PolledState) also waits on this clock, so the hook holds only the first pulse body's
    // thread, taken from the pulse spawn seam (#2598).
    alpacacore::vendor::celestron::nexstar_seams_for_testing(*driver).pulse_spawn.set([&](std::function<void()> body) {
        return std::thread([&pulse_thread, body = std::move(body)] {
            std::thread::id none{};
            pulse_thread.compare_exchange_strong(none, std::this_thread::get_id());
            body();
        });
    });
    clock.set_before_block([&](const std::function<bool()>& pred) {
        if (std::this_thread::get_id() != pulse_thread.load()) return;
        if (fired.fetch_add(1) == 0) {
            at_window.store(true);
            // The slot runs the predicate and the block under its one mutex,
            // so the reaper's cancel cannot reach the body until it blocks:
            // hold the task in the window for a moment of real time.
            const auto give_up = std::chrono::steady_clock::now() + std::chrono::milliseconds(100);
            while (!pred() && std::chrono::steady_clock::now() < give_up) {
                std::this_thread::yield();
            }
        }
    });
    driver->pulse_guide(0, 4000);  // North: longer than one 2.55 s chunk, so a chained task parks on the clock
    REQUIRE(wait_until([&] { return at_window.load(); }, 3s));

    // The superseding pulse reaps the parked one: cancel, notify, join.
    std::atomic<bool> reaped{false};
    std::optional<std::string> reaper_error;
    std::thread reaper([&] {
        reaper_error = thrown_by([&] { driver->pulse_guide(0, 300); });
        reaped.store(true);
    });
    CHECK(wait_until([&] { return reaped.load(); }, 2s));

    // Whatever happened, reaching the timer's deadline wakes it, so the case ends instead of hanging in a join.
    clock.advance(std::chrono::seconds(5));
    reaper.join();
    INFO("reaper threw: " << reaper_error.value_or(""));
    REQUIRE_FALSE(reaper_error.has_value());
    driver->set_connected(false);
    driver.reset();
    clock.set_before_block(nullptr);
}

// #2409 (#2396 AB-9): a MoveAxis left running is stopped once it has run kMaxMoveAxisDuration (60 s) with no new
// MoveAxis, by the status poll on the task clock, and Slewing raises the stop until the next motion command.
namespace {

// Steps the fake clock `total` one second at a time, letting each woken body settle.
void step_virtual(alpacacore::test::FakeTaskClock& clock, std::chrono::seconds total) {
    for (auto spent = std::chrono::seconds(0); spent < total; spent += std::chrono::seconds(1)) {
        clock.wait_for_waiters(1, std::chrono::milliseconds(100));
        clock.advance(std::chrono::seconds(1));
        clock.wait_for_woken_settled(std::chrono::seconds(2));
    }
}

// The same in 250 ms steps: a cap's verified stop reads once per round of its own (#2651), so a step of a second is
// too coarse to let one verify.
void step_virtual_fine(alpacacore::test::FakeTaskClock& clock, std::chrono::seconds total) {
    for (auto spent = std::chrono::milliseconds(0); spent < total; spent += std::chrono::milliseconds(250)) {
        clock.wait_for_waiters(1, std::chrono::milliseconds(100));
        clock.advance(std::chrono::milliseconds(250));
        clock.wait_for_woken_settled(std::chrono::seconds(2));
    }
}

// Runs `move_axis` (a non-zero MoveAxis), then waits until its cap body waits on the clock, so the cap's 60 s starts
// at this virtual time. The steps above take any waiter as their rendezvous, and the status poll is one: a cap body
// that reached its wait after the first step stamped a later deadline and could fire after the case's last step
// (#2651). The rendezvous is the wait count, which only the new body's wait raises once the poll is parked (no step
// runs here); a replaced body may still be registered for a moment.
template <typename Fn>
void start_cap(alpacacore::test::FakeTaskClock& clock, Fn&& move_axis) {
    REQUIRE(clock.wait_for_waiters(1, std::chrono::seconds(5)));  // the status poll
    const auto before = clock.wait_count();
    move_axis();
    REQUIRE(clock.wait_for_wait_count(before + 1, std::chrono::seconds(5)));
}

// The rate-0 fixed-rate moves the fake recorded for `axis` (device 0x10 RA, 0x11 Dec; ops 0x24/0x25, rate byte 0;
// one stop sends both).
int axis_stop_count(FakeCelestronHandset& st, int axis) {
    const auto device = static_cast<unsigned char>(axis == 0 ? 0x10 : 0x11);
    std::lock_guard<std::mutex> lock(st.command_mutex);
    return static_cast<int>(std::count_if(st.commands.begin(), st.commands.end(), [device](const std::string& c) {
        return c.size() >= 5 && c[0] == 'P' && static_cast<unsigned char>(c[2]) == device &&
               (static_cast<unsigned char>(c[3]) == 0x24 || static_cast<unsigned char>(c[3]) == 0x25) &&
               static_cast<unsigned char>(c[4]) == 0;
    }));
}

}  // namespace

TEST_CASE("Celestron MoveAxis - a MoveAxis with no new MoveAxis for 60 s is stopped and Slewing raises it",
          "[celestron][telescope][async][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    const int axis = GENERATE(0, 1);

    start_cap(clock, [&] { REQUIRE_NOTHROW(driver->move_axis(axis, 1.0)); });
    const int stops_before = axis_stop_count(*st, axis);
    step_virtual(clock, std::chrono::seconds(58));
    CHECK(read_slewing(*driver) == SlewingRead::True);  // short of the bound: still running
    CHECK(axis_stop_count(*st, axis) == stops_before);
    step_virtual_fine(clock, std::chrono::seconds(6));  // the cap at 60 s, its verified stop after it
    std::string message;
    CHECK(read_slewing(*driver, &message) == SlewingRead::Threw);
    CHECK(message.find("ran 60 s, the longest allowed; the driver stopped it") != std::string::npos);
    CHECK(axis_stop_count(*st, axis) == stops_before + 2);  // one stop (both fixed-rate commands), verified at once
    // The next motion command clears it.
    REQUIRE_NOTHROW(driver->move_axis(axis, 0.0));
    CHECK(read_slewing(*driver) == SlewingRead::False);
    driver->set_connected(false);
}

// #2642: a configured cap stops a MoveAxis at its own time, not at the 60 s default.
TEST_CASE("Celestron MoveAxis - a configured 20 s cap stops a MoveAxis at 20 s, not 60 s",
          "[celestron][telescope][async][goto-safety][motion-limits]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    driver->set_move_axis_time_limit(std::chrono::seconds(20));
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));

    start_cap(clock, [&] { REQUIRE_NOTHROW(driver->move_axis(0, 1.0)); });
    const int stops_before = axis_stop_count(*st, 0);
    step_virtual(clock, std::chrono::seconds(18));
    CHECK(read_slewing(*driver) == SlewingRead::True);
    CHECK(axis_stop_count(*st, 0) == stops_before);
    step_virtual_fine(clock, std::chrono::seconds(6));  // the cap at 20 s, its verified stop after it
    std::string message;
    CHECK(read_slewing(*driver, &message) == SlewingRead::Threw);
    CHECK(message.find("ran 20 s, the longest allowed") != std::string::npos);
    CHECK(axis_stop_count(*st, 0) == stops_before + 2);
    driver->set_connected(false);
}

// #2856: the cap's stop ends the MoveAxis in the lease book, so a later slew no route started gets the configured
// silence interval.
TEST_CASE("Celestron MoveAxis - a cap stop ends that MoveAxis in the lease book",
          "[celestron][telescope][async][goto-safety][move-axis-lease]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    auto& book = driver->move_axis_leases();
    start_cap(clock, [&] { REQUIRE_NOTHROW(driver->move_axis(1, 1.0)); });
    book.note_move_axis("client-1", 1, 1.0, Clock::now(), book.generation());  // as the moveaxis route notes it
    step_virtual(clock, std::chrono::seconds(58));
    CHECK(book.move_axis_running());
    step_virtual_fine(clock, std::chrono::seconds(6));
    REQUIRE(read_slewing(*driver) == SlewingRead::Threw);  // the cap's verified stop was kept
    CHECK_FALSE(book.move_axis_running());
    driver->set_connected(false);
}

// #2409 review, #2651: a cap stop the mount never answers is sent 3 times by the cap's verified stop and no more; the
// failure it keeps is logged at WARN once per overdue MoveAxis.
TEST_CASE("Celestron MoveAxis - a cap stop that keeps failing is sent 3 times and logged once",
          "[celestron][telescope][async][goto-safety]") {
    std::atomic<int> stop_errors{0};
    struct SinkGuard {
        alpacacore::logging::LogSink previous = alpacacore::logging::get_log_sink();
        ~SinkGuard() { alpacacore::logging::set_log_sink(previous); }
    } sink_guard;
    alpacacore::logging::set_log_sink(
        [&](alpacacore::logging::LogLevel level, std::string_view component, std::string_view message) {
            if (level == alpacacore::logging::LogLevel::Warn && component == "Celestron" &&
                message.find("the longest allowed") != std::string_view::npos &&
                message.find("the stop failed") != std::string_view::npos) {
                ++stop_errors;
            }
        });
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock, kUnansweredTimeoutMs);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    // The status poll would fail against the silent mount too, and on a loaded host enough of its failures reach the
    // link-loss threshold before the third stop: the driver closes the transport, so that stop finds no link.
    alpacacore::vendor::celestron::set_status_poll_paused_for_testing(*driver, true);

    start_cap(clock, [&] { REQUIRE_NOTHROW(driver->move_axis(0, 1.0)); });
    step_virtual(clock, std::chrono::seconds(59));
    st->silent.store(true);  // every stop from here on goes unanswered
    // Each exchange of the cap body with the silent mount waits out the reply timeout in real time, so a round's
    // reads and resend take longer than the steps above wait for a woken body. Step one stop round (1 s) at a time,
    // each once the body is parked again beside the paused poll, until the WARN: it comes after the third stop, so the
    // count is final by then.
    const auto bound = Clock::now() + std::chrono::seconds(60);
    while (stop_errors.load() < 1 && Clock::now() < bound) {
        if (!clock.wait_for_waiters(2, std::chrono::milliseconds(100))) continue;
        clock.advance(std::chrono::seconds(1));
        clock.wait_for_woken_settled(std::chrono::seconds(10));
    }
    st->silent.store(false);
    CHECK(stop_errors.load() == 1);
    // The stop was sent again by the verified stop, 3 times in all, and not again after that.
    CHECK(st->muted_ra_stops.load() == 3);
    step_virtual_fine(clock, std::chrono::seconds(10));
    CHECK(st->muted_ra_stops.load() == 3);
    driver->set_connected(false);
}

TEST_CASE("Celestron MoveAxis - each new MoveAxis starts the 60 s bound again",
          "[celestron][telescope][async][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));

    start_cap(clock, [&] { REQUIRE_NOTHROW(driver->move_axis(0, 1.0)); });
    step_virtual(clock, std::chrono::seconds(40));
    start_cap(clock, [&] { REQUIRE_NOTHROW(driver->move_axis(0, 1.0)); });  // a client renewing its move
    const int stops_before = axis_stop_count(*st, 0);
    step_virtual(clock, std::chrono::seconds(40));  // 80 s after the first MoveAxis, 40 s after the second
    CHECK(read_slewing(*driver) == SlewingRead::True);
    CHECK(axis_stop_count(*st, 0) == stops_before);
    step_virtual(clock, std::chrono::seconds(19));  // 59 s after the second MoveAxis
    step_virtual_fine(clock, std::chrono::seconds(6));
    CHECK(read_slewing(*driver) == SlewingRead::Threw);
    CHECK(axis_stop_count(*st, 0) == stops_before + 2);
    driver->set_connected(false);
}

// #2651 review: a rate command that throws (a serial timeout) may still have reached the mount, so the jog it started
// keeps its 60 s cap and the cap's stop goes out.
TEST_CASE("Celestron MoveAxis - a rate command that throws still leaves the jog its 60 s cap",
          "[celestron][telescope][async][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock, kUnansweredTimeoutMs);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));

    st->silent.store(true);  // the rate command goes unanswered
    start_cap(clock, [&] { CHECK_THROWS(driver->move_axis(0, 1.0)); });
    st->silent.store(false);
    const int stops_before = axis_stop_count(*st, 0);
    step_virtual(clock, std::chrono::seconds(59));
    step_virtual_fine(clock, std::chrono::seconds(8));
    CHECK(axis_stop_count(*st, 0) > stops_before);
    driver->set_connected(false);
}

// #2651 review: a cap the slot refuses (no thread) leaves no jog running uncapped: MoveAxis stops the axis it just
// started and fails.
TEST_CASE("Celestron MoveAxis - a cap the slot cannot start stops the axis and fails the MoveAxis",
          "[celestron][telescope][async][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock, kUnansweredTimeoutMs);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    const bool jog_answered = GENERATE(false, true);
    const bool stop_answered = GENERATE(false, true);
    alpacacore::vendor::celestron::set_status_poll_paused_for_testing(*driver, true);
    alpacacore::vendor::celestron::nexstar_seams_for_testing(*driver).move_axis_cap_spawn.set(
        [&](std::function<void()>) -> std::thread {
            st->silent.store(!stop_answered);  // The first jog exchange has completed.
            throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
        });

    st->silent.store(!jog_answered);
    const int stops_before = axis_stop_count(*st, 0);
    try {
        driver->move_axis(0, 1.0);
        FAIL("MoveAxis returned success although no cap limits the move");
    } catch (const alpacacore::AlpacaException& ex) {
        CHECK(ex.error_code() == alpacacore::AlpacaError::DriverException);
        const std::string reason = ex.what();
        if (jog_answered) {
            CHECK(reason.find("MoveAxis on axis 0: the cap could not start") != std::string::npos);
            CHECK((reason.find("the axis was stopped") != std::string::npos) == stop_answered);
            CHECK((reason.find("the emergency stop failed: ") != std::string::npos) == !stop_answered);
        } else {
            CHECK(reason.find("Timeout waiting for Celestron response") != std::string::npos);
            CHECK(reason.find("the cap could not start") == std::string::npos);
        }
    }
    st->silent.store(false);
    if (stop_answered) {
        CHECK(axis_stop_count(*st, 0) > stops_before);
    } else {
        CHECK(st->muted_ra_stops.load() == 1);
    }
    CHECK(driver->get_slewing() == !stop_answered);
    REQUIRE_NOTHROW(driver->move_axis(0, 0.0));
    CHECK_FALSE(driver->get_slewing());
    driver->set_connected(false);
}

// #3304: a refused cap start's stop never follows a newer MoveAxis on the wire. The MoveAxis holds initiator_mutex_
// across the cap start and its emergency stop, and the stop goes out only while the MoveAxis's claim holds, so a newer
// MoveAxis that arrives while the slot refuses lands after the stop and keeps its jog.
TEST_CASE("Celestron MoveAxis - a refused cap start's stop goes out before a newer MoveAxis, never after it",
          "[celestron][telescope][async][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    // The scaled rate of the last variable-rate frame (ops 6/7) on RA: 0 is a stop, 2 deg/s is 28800.
    const auto last_ra_rate = [&] {
        std::lock_guard<std::mutex> lock(st->command_mutex);
        for (auto it = st->commands.rbegin(); it != st->commands.rend(); ++it) {
            const std::string& c = *it;
            if (c.size() >= 6 && c[0] == 'P' && static_cast<unsigned char>(c[2]) == 0x10 && (c[3] == 6 || c[3] == 7)) {
                return (static_cast<unsigned char>(c[4]) << 8) | static_cast<unsigned char>(c[5]);
            }
        }
        return -1;
    };
    std::thread newer;
    std::atomic<bool> newer_threw{false};
    std::atomic<int> spawns{0};
    alpacacore::vendor::celestron::nexstar_seams_for_testing(*driver).move_axis_cap_spawn.set(
        [&](std::function<void()> body) -> std::thread {
            if (spawns.fetch_add(1) > 0) return std::thread(std::move(body));  // the newer MoveAxis's cap
            newer = std::thread([&] {
                try {
                    driver->move_axis(0, 2.0);
                } catch (const std::exception&) {
                    newer_threw = true;
                }
            });
            // Give the newer MoveAxis the time to reach the wire, were nothing holding it back.
            static_cast<void>(wait_until([&] { return last_ra_rate() == 28800; }, std::chrono::milliseconds(500)));
            throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
        });

    CHECK_THROWS_AS(driver->move_axis(0, 1.0), alpacacore::AlpacaException);
    REQUIRE(newer.joinable());
    newer.join();
    CHECK_FALSE(newer_threw.load());
    CHECK(last_ra_rate() == 28800);  // the newer MoveAxis's rate is the last on the wire: no stop followed it
    CHECK(read_slewing(*driver) == SlewingRead::True);
    driver->set_connected(false);
}

// #2651: the cap stop is verified, and a mount that keeps moving through it is stopped 3 times, then Slewing raises the
// kept error and nothing more goes out for this move.
TEST_CASE("Celestron MoveAxis - a cap stop the mount ignores is sent 3 times and Slewing raises it",
          "[celestron][telescope][async][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));

    namespace cel = alpacacore::vendor::celestron;
    const bool takeover = GENERATE(false, true);
    std::atomic<bool> claimed{false};
    if (takeover) {
        cel::nexstar_seams_for_testing(*driver).failure_stop.set([&](cel::FailureStopStep step) {
            if (step != cel::FailureStopStep::AxisCapPublish) return;
            st->goto_never_ends = true;
            driver->slew_to_coordinates_async(no_flip_ra_hours(), 20.0);
            // The jog is the cap's until its stop is answered, which comes before the GOTO (#4014).
            claimed = wait_until([&] { return st->goto_count.load() == 1; }, 5s);
        });
    }
    start_cap(clock, [&] { REQUIRE_NOTHROW(driver->move_axis(0, 1.0)); });  // RA: the fake handset drifts RA only
    const int stops_before = axis_stop_count(*st, 0);
    step_virtual(clock, std::chrono::seconds(59));
    st->unsettled.store(true);  // the mount keeps moving through every stop
    step_virtual_fine(clock, std::chrono::seconds(8));
    // The cap's stops, and the one a slew sends before its GOTO because the axis may still turn (#4014).
    const int stops = stops_before + (3 + (takeover ? 1 : 0)) * 2;
    if (takeover) {
        REQUIRE(wait_until([&] { return claimed.load(); }, 5s));
        CHECK(read_slewing(*driver) == SlewingRead::True);
        CHECK(driver->get_target_declination() == 20.0);
        cel::nexstar_seams_for_testing(*driver).failure_stop.set(nullptr);
    } else {
        std::string message;
        CHECK(read_slewing(*driver, &message) == SlewingRead::Threw);
        CHECK(message.find("ran 60 s, the longest allowed; the stop failed: ") != std::string::npos);
        CHECK(message.find(alpacacore::util::kStopNotVerifiedText) != std::string::npos);
    }
    CHECK(axis_stop_count(*st, 0) == stops);
    step_virtual_fine(clock, std::chrono::seconds(10));
    CHECK(axis_stop_count(*st, 0) == stops);  // no retry from the cap
    st->unsettled.store(false);
    driver->set_connected(false);
}

// #2651 (decision 0006 rules 3 and 6): a MoveAxis(axis, 0) takes the axis, so the cap whose 60 s passes right after it
// sends no stop of its own.
TEST_CASE("Celestron MoveAxis - a MoveAxis(axis, 0) that lands as the cap fires gets no cap stop after it",
          "[celestron][telescope][async][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    const int axis = GENERATE(0, 1);

    REQUIRE_NOTHROW(driver->move_axis(axis, 1.0));
    step_virtual(clock, std::chrono::seconds(59));
    REQUIRE_NOTHROW(driver->move_axis(axis, 0.0));
    const int stops_after_client = axis_stop_count(*st, axis);
    step_virtual_fine(clock, std::chrono::seconds(8));  // the first move's 60 s passes
    CHECK(axis_stop_count(*st, axis) == stops_after_client);
    CHECK(read_slewing(*driver) == SlewingRead::False);
    driver->set_connected(false);
}

// #2651: FindHome takes both axes from a MoveAxis, as Park and the slews do, so the jog no longer reports Slewing once
// the home lands, and the MoveAxis cap sends no stop and raises nothing at the jog's 60 s.
TEST_CASE("Celestron MoveAxis - a FindHome over a jog reads not slewing once home and leaves no cap",
          "[celestron][telescope][async][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    const int axis = GENERATE(0, 1);

    REQUIRE_NOTHROW(driver->move_axis(axis, 1.0));
    step_virtual(clock, std::chrono::seconds(5));
    // A step taken before the status poll parks is lost to it, so on a loaded host three 1 s steps could pass with no
    // home check. The case pauses the poll and runs one tick itself instead.
    alpacacore::vendor::celestron::set_status_poll_paused_for_testing(*driver, true);
    REQUIRE_NOTHROW(driver->find_home());
    st->no_motion.store(true);  // the mount that took the home reports no GOTO on L
    const int stops_before = axis_stop_count(*st, axis);
    REQUIRE(alpacacore::vendor::celestron::poll_status_now_for_testing(*driver));  // MC_LEVEL_DONE answers done
    REQUIRE(driver->get_at_home());
    CHECK(read_slewing(*driver) == SlewingRead::False);
    alpacacore::vendor::celestron::set_status_poll_paused_for_testing(*driver, false);
    step_virtual(clock, std::chrono::seconds(60));  // past the jog's 60 s
    CHECK(read_slewing(*driver) == SlewingRead::False);
    CHECK(axis_stop_count(*st, axis) == stops_before);
    driver->set_connected(false);
}

// #2409 (#2396 AB-10): a site or time write changes the handset's pointing and limit maths, so none goes out while a
// motion the driver started runs: a MoveAxis on either axis, or a GOTO.
TEST_CASE("Celestron site - site and time writes are refused while the mount moves",
          "[celestron][telescope][async][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;  // AbortSlew's verified stop waits on the task clock (decision 0005)
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    using alpacacore::test::require_alpaca_error;
    const auto writes_refused = [&] {
        const int before = st->command_count('W') + st->command_count('H');
        require_alpaca_error([&] { driver->set_site_latitude(10.0); }, alpacacore::AlpacaError::InvalidOperation);
        require_alpaca_error([&] { driver->set_site_longitude(10.0); }, alpacacore::AlpacaError::InvalidOperation);
        require_alpaca_error([&] { driver->set_utc_date(std::chrono::system_clock::now()); },
                             alpacacore::AlpacaError::InvalidOperation);
        return st->command_count('W') + st->command_count('H') == before;  // no site or time write went out
    };

    SECTION("a MoveAxis") {
        const int axis = GENERATE(0, 1);
        REQUIRE_NOTHROW(driver->move_axis(axis, 1.0));
        CHECK(writes_refused());
        REQUIRE_NOTHROW(driver->move_axis(axis, 0.0));
    }
    SECTION("a GOTO") {
        st->goto_never_ends.store(true);
        REQUIRE_NOTHROW(driver->slew_to_coordinates_async(no_flip_ra_hours(), 20.0));
        REQUIRE(wait_until([&] { return st->goto_count.load() > 0; }, 5s));
        CHECK(writes_refused());
        REQUIRE_NOTHROW(driver->abort_slew());
        st->goto_never_ends.store(false);
        // #2409: Slewing (and the refusal) holds until the verified stop sees the mount still. Each step waits for the
        // status poll and the stop check on the clock.
        for (int i = 0; i < 100 && read_slewing(*driver) == SlewingRead::True; ++i) {
            if (!clock.wait_for_waiters(2, std::chrono::seconds(5))) break;
            clock.advance(std::chrono::milliseconds(100));
            clock.wait_for_woken_settled(std::chrono::seconds(2));
        }
        REQUIRE(read_slewing(*driver) == SlewingRead::False);
    }
    // Stopped, the write goes out again.
    CHECK_NOTHROW(driver->set_site_latitude(10.0));
    driver->set_connected(false);
}

// Decision 0022: the 8 s Slewing hold is a util::HoldWindow, armed when a GOTO starts. The async slew body polls the
// mount for its landing, not the window (rule 3), and clears the window when it lands (rule 2), so a GOTO the mount
// reports done after 1.5 s reads Slewing false well before the hold would have ended.
TEST_CASE("Celestron hold window - an async GOTO reports landed before the 8 s hold ends",
          "[celestron][telescope][hold-window]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    alpacacore::vendor::celestron::set_status_poll_paused_for_testing(*driver, true);

    const auto start = clock.now();
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(no_flip_ra_hours(), 20.0));
    CHECK(driver->get_slewing());
    REQUIRE(wait_until([&] { return st->goto_count.load() > 0; }, 5s));
    REQUIRE(clock.wait_for_waiters(2, std::chrono::seconds(2)));  // the paused poll and the slew body
    REQUIRE(advance_until(clock, [&] { return clock.now() - start >= std::chrono::seconds(4); }));
    CHECK_FALSE(st->goto_in_progress());
    // The body lands (its tracking restore and landing read run on real time); virtual time stays at 4 s.
    CHECK(wait_until([&] { return !driver->get_slewing(); }, 3s));
    CHECK(clock.now() - start < std::chrono::seconds(8));
    driver->set_connected(false);
}

// Rule 2: AbortSlew clears the hold. Once the superseded slew body has ended, nothing else holds Slewing true.
TEST_CASE("Celestron hold window - AbortSlew inside the hold clears Slewing once its stop verifies",
          "[celestron][telescope][hold-window]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    alpacacore::vendor::celestron::set_status_poll_paused_for_testing(*driver, true);

    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(no_flip_ra_hours(), 20.0));
    REQUIRE(wait_until([&] { return st->goto_count.load() > 0; }, 5s));
    REQUIRE(clock.wait_for_waiters(2, std::chrono::seconds(2)));  // the paused poll and the slew body
    clock.advance(std::chrono::seconds(1));
    REQUIRE(clock.wait_for_woken_settled(std::chrono::seconds(2)));
    REQUIRE(driver->get_slewing());

    const auto aborted_at = clock.now();
    const auto waits_before = clock.wait_count();
    REQUIRE_NOTHROW(driver->abort_slew());
    // #2409: the stop of a mount in motion is verified before Slewing reads false: the stop check (its own task-clock
    // waiter beside the paused poll) reads the mount still, which ends the hold (the superseded body wakes, sees the
    // claim and ends). The clearing is the verified stop's, not the 8 s hold's expiry.
    // Step only once the stop check waits and the superseded body has left: the paused poll alone meets
    // advance_until()'s rendezvous, so a stop check slow to start would let virtual time run past the hold.
    REQUIRE(wait_until([&] { return clock.wait_count() > waits_before && clock.waiter_count() == 2; }, 5s));
    REQUIRE(advance_until(
        clock, [&] { return read_slewing(*driver) != SlewingRead::True; }, std::chrono::milliseconds(100)));
    CHECK(read_slewing(*driver) == SlewingRead::False);
    CHECK(clock.now() - aborted_at < std::chrono::seconds(7));
    driver->set_connected(false);
}

// A pulse holds the other coordinate only while no pulse is moving that axis.
TEST_CASE("Celestron hold window - a pulse holds the other coordinate only once its own pulse window has closed",
          "[celestron][telescope][hold-window][pulseguiding]") {
    const bool first_ra = GENERATE(false, true);
    for (const bool first_running : {false, true}) {
        CAPTURE(first_ra, first_running);
        alpacacore::test::FakeTaskClock clock;
        auto st = make_handset();
        alpacacore::test::FakeMountServer server(st->responder());
        REQUIRE(server.ok());
        auto driver = make_driver(server.port(), clock);
        REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
        REQUIRE(driver->get_can_pulse_guide());
        alpacacore::vendor::celestron::set_status_poll_paused_for_testing(*driver, true);

        driver->pulse_guide(first_ra ? 2 : 0, first_running ? 5000 : 500);
        clock.advance(std::chrono::milliseconds(1600));
        REQUIRE(clock.wait_for_woken_settled(std::chrono::seconds(2)));
        REQUIRE(driver->get_is_pulse_guiding() == first_running);
        const auto coordinate = [&] { return first_ra ? driver->get_right_ascension() : driver->get_declination(); };
        (void)coordinate();  // consume the first pulse's one-shot correction
        const double before = coordinate();
        driver->pulse_guide(first_ra ? 0 : 2, 1500);
        st->set_position("13AB0500,21000500#");
        REQUIRE(alpacacore::vendor::celestron::poll_status_now_for_testing(*driver));
        const double during = coordinate();
        if (first_running) {
            CHECK(std::abs(during - before) > 0.05);  // the simulated encoder changed on both axes
        } else {
            CHECK(std::abs(during - before) < 1e-9);  // held at the pre-pulse value
        }
        driver->set_connected(false);
    }
}

// Decision 0022 rule 2 (#1833): the closing of the three rule 2 gaps the Adoption row named.
namespace {

// An MC_AUX_GUIDE pass-through to the RA (axis 0) or Dec (axis 1) motor, as FakeCelestronHandset counts them.
bool is_guide_command(const std::string& chunk, int axis) {
    const auto device = static_cast<unsigned char>(axis == 0 ? 0x10 : 0x11);
    return chunk.size() >= 8 && chunk[0] == 'P' && static_cast<unsigned char>(chunk[2]) == device &&
           static_cast<unsigned char>(chunk[3]) == 0x26;
}

}  // namespace

// The per-axis pulse window is armed before the MC_AUX_GUIDE write: IsPulseGuiding read while the mount receives the
// command, with mutex_ free for the exchange, is already true.
TEST_CASE("Celestron hold window - the pulse window is armed before the guide command is written",
          "[celestron][telescope][hold-window][pulseguiding]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    std::atomic<alpacacore::TelescopeDriver*> probe{nullptr};
    std::atomic<int> guiding_at_write{-1};  // -1 not read, 0 false, 1 true, 2 threw
    const auto inner = st->responder();
    alpacacore::test::FakeMountServer server([&, inner](const std::string& chunk) {
        if (auto* driver = probe.load(); driver != nullptr && is_guide_command(chunk, 0)) {
            try {
                guiding_at_write.store(driver->get_is_pulse_guiding() ? 1 : 0);
            } catch (...) {
                guiding_at_write.store(2);
            }
        }
        return inner(chunk);
    });
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    REQUIRE(driver->get_can_pulse_guide());
    alpacacore::vendor::celestron::set_status_poll_paused_for_testing(*driver, true);

    probe.store(driver.get());
    REQUIRE_NOTHROW(driver->pulse_guide(2, 500));  // East, RA: one chunk
    probe.store(nullptr);
    CHECK(guiding_at_write.load() == 1);
    CHECK(driver->get_is_pulse_guiding());
    driver->set_connected(false);
}

// A guide write the mount never answers throws, and the window armed before it closes again: IsPulseGuiding reads
// false at once, not for the pulse plus the 1 s completion delay.
TEST_CASE("Celestron hold window - a failed guide write leaves IsPulseGuiding false",
          "[celestron][telescope][hold-window][pulseguiding]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    std::atomic<bool> swallow_guide{false};
    const auto inner = st->responder();
    alpacacore::test::FakeMountServer server([&, inner](const std::string& chunk) {
        if (swallow_guide.load() && is_guide_command(chunk, 1)) {
            return std::string();  // unanswered: the wrapper times out
        }
        return inner(chunk);
    });
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock, kUnansweredTimeoutMs);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    REQUIRE(driver->get_can_pulse_guide());
    alpacacore::vendor::celestron::set_status_poll_paused_for_testing(*driver, true);

    swallow_guide.store(true);
    const auto start = clock.now();
    CHECK_THROWS_AS(driver->pulse_guide(0, 2000), alpacacore::AlpacaException);  // North, Dec
    swallow_guide.store(false);
    REQUIRE(clock.now() - start < std::chrono::seconds(3));  // virtual time has not reached the window's end
    CHECK_FALSE(driver->get_is_pulse_guiding());
    driver->set_connected(false);
}

// A blocking SlewToCoordinates whose GOTO reaches the hand controller but whose reply is lost throws. The mount may
// be slewing, so the driver stops it as the async body's fail_slew() does, after the GOTO, before the error reaches
// the client. An answered stop ends the 8 s hold armed before the send: Slewing reads false at once. A stop that
// fails too keeps the failure in Slewing, because the mount may still be moving.
TEST_CASE("Celestron hold window - a blocking SlewToCoordinates whose GOTO send fails leaves Slewing false",
          "[celestron][telescope][hold-window]") {
    for (const bool stop_fails : {false, true}) {
        CAPTURE(stop_fails);
        alpacacore::test::FakeTaskClock clock;
        auto st = make_handset(clock);
        std::atomic<bool> lose_goto_reply{false};
        const auto inner = st->responder();
        alpacacore::test::FakeMountServer server([&, inner](const std::string& chunk) {
            std::string reply = inner(chunk);
            if (lose_goto_reply.load() && !chunk.empty() && (chunk[0] == 'R' || chunk[0] == 'r')) {
                return std::string();  // the mount took the GOTO; its reply is lost and the wrapper times out
            }
            return reply;
        });
        REQUIRE(server.ok());
        auto driver = make_driver(server.port(), clock, kUnansweredTimeoutMs);
        REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
        alpacacore::vendor::celestron::set_status_poll_paused_for_testing(*driver, true);
        REQUIRE(read_slewing(*driver) == SlewingRead::False);

        lose_goto_reply.store(true);
        st->reject_stop.store(stop_fails);
        const auto start = clock.now();
        CHECK_THROWS_AS(driver->slew_to_coordinates(no_flip_ra_hours(), 20.0), alpacacore::AlpacaException);
        lose_goto_reply.store(false);
        st->reject_stop.store(false);
        REQUIRE(st->goto_count.load() == 1);                     // the mount accepted the GOTO
        REQUIRE(clock.now() - start < std::chrono::seconds(8));  // virtual time has not reached the hold's end
        if (stop_fails) {
            CHECK(read_slewing(*driver) == SlewingRead::Threw);
        } else {
            CHECK(st->cancel_goto_count.load() == 1);
            CHECK(st->cancel_first_seq.load() > st->goto_last_seq.load());  // the stop went out after the GOTO
            CHECK_FALSE(st->goto_in_progress());
            CHECK(read_slewing(*driver) == SlewingRead::False);
        }
        driver->set_connected(false);
    }
}

// The same for the flip decision's pier read, which runs after the publish and before any GOTO: the hand controller
// never answers it, the call throws, and Slewing reads false at once.
TEST_CASE("Celestron hold window - a blocking SlewToCoordinates whose pier read fails leaves Slewing false",
          "[celestron][telescope][hold-window]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    std::atomic<bool> swallow_pier{false};
    std::atomic<int> pier_reads{0};
    const auto inner = st->responder();
    alpacacore::test::FakeMountServer server([&, inner](const std::string& chunk) {
        if (swallow_pier.load() && chunk == "p") {
            ++pier_reads;
            return std::string();  // unanswered: the wrapper times out
        }
        return inner(chunk);
    });
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock, kUnansweredTimeoutMs);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    alpacacore::vendor::celestron::set_status_poll_paused_for_testing(*driver, true);
    REQUIRE(read_slewing(*driver) == SlewingRead::False);

    swallow_pier.store(true);
    const auto start = clock.now();
    CHECK_THROWS_AS(driver->slew_to_coordinates(no_flip_ra_hours(), 20.0), alpacacore::AlpacaException);
    swallow_pier.store(false);
    REQUIRE(pier_reads.load() == 1);
    REQUIRE(st->goto_requests.load() == 0);
    REQUIRE(clock.now() - start < std::chrono::seconds(8));  // virtual time has not reached the hold's end
    CHECK(read_slewing(*driver) == SlewingRead::False);
    driver->set_connected(false);
}

// The rollback after a failed pier read puts back the Slewing value the client was served, which the status poll
// took from the mount, not the driver's own last write: a GOTO started from the hand pad reads true before the call
// and still reads true after it throws.
TEST_CASE("Celestron hold window - a failed pier read keeps the polled Slewing of a hand-pad GOTO",
          "[celestron][telescope][hold-window]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    std::atomic<bool> swallow_pier{false};
    const auto inner = st->responder();
    alpacacore::test::FakeMountServer server([&, inner](const std::string& chunk) {
        if (swallow_pier.load() && chunk == "p") {
            return std::string();  // unanswered: the wrapper times out
        }
        return inner(chunk);
    });
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock, kUnansweredTimeoutMs);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    alpacacore::vendor::celestron::set_status_poll_paused_for_testing(*driver, true);
    REQUIRE(read_slewing(*driver) == SlewingRead::False);

    st->goto_never_ends.store(true);
    st->goto_seen.store(true);  // a GOTO from the hand pad: the driver sent nothing
    REQUIRE(alpacacore::vendor::celestron::poll_status_now_for_testing(*driver));
    REQUIRE(read_slewing(*driver) == SlewingRead::True);

    swallow_pier.store(true);
    CHECK_THROWS_AS(driver->slew_to_coordinates(no_flip_ra_hours(), 20.0), alpacacore::AlpacaException);
    swallow_pier.store(false);
    REQUIRE(st->goto_requests.load() == 0);
    CHECK(read_slewing(*driver) == SlewingRead::True);
    driver->set_connected(false);
}

// A blocking SlewToCoordinates that takes over a FindHome keeps its flag until its GOTO is out. When
// the GOTO's reply is lost and the stops after it are answered, the mount is stopped: the MoveAxis or FindHome is
// over with it, so Slewing reads false at once, not until a later MoveAxis(axis, 0) or AbortSlew.
TEST_CASE("Celestron hold window - a failed blocking GOTO send ends a superseded MoveAxis or FindHome",
          "[celestron][telescope][hold-window]") {
    for (const bool homing : {false, true}) {
        CAPTURE(homing);
        alpacacore::test::FakeTaskClock clock;
        auto st = make_handset(clock);
        std::atomic<bool> lose_goto_reply{false};
        const auto inner = st->responder();
        alpacacore::test::FakeMountServer server([&, inner](const std::string& chunk) {
            std::string reply = inner(chunk);
            if (lose_goto_reply.load() && !chunk.empty() && (chunk[0] == 'R' || chunk[0] == 'r')) {
                return std::string();  // the mount took the GOTO; its reply is lost and the wrapper times out
            }
            return reply;
        });
        REQUIRE(server.ok());
        auto driver = make_driver(server.port(), clock);
        REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
        alpacacore::vendor::celestron::set_status_poll_paused_for_testing(*driver, true);

        if (homing) {
            REQUIRE_NOTHROW(driver->find_home());
        } else {
            REQUIRE_NOTHROW(driver->move_axis(0, 2.0));
        }
        REQUIRE(read_slewing(*driver) == SlewingRead::True);

        lose_goto_reply.store(true);
        CHECK_THROWS_AS(driver->slew_to_coordinates(no_flip_ra_hours(), 20.0), alpacacore::AlpacaException);
        lose_goto_reply.store(false);
        REQUIRE(st->goto_requests.load() == 1);      // the GOTO went out
        // The stop after it was answered, and the one that ended the MoveAxis before the GOTO (#4014).
        REQUIRE(st->cancel_goto_count.load() == (homing ? 1 : 2));
        CHECK(read_slewing(*driver) == SlewingRead::False);
        driver->set_connected(false);
    }
}

// A failed AbortSlew stop is stored and Slewing raises it, because the mount may still be moving. A blocking
// SlewToCoordinates whose flip pier read is never answered fails before any GOTO byte goes out, so nothing it did
// reached the mount: the stored stop failure is still what Slewing raises, not the false the rollback serves.
TEST_CASE("Celestron hold window - a failed pier read keeps a stored AbortSlew stop failure",
          "[celestron][telescope][hold-window]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    std::atomic<bool> swallow_pier{false};
    const auto inner = st->responder();
    alpacacore::test::FakeMountServer server([&, inner](const std::string& chunk) {
        if (swallow_pier.load() && chunk == "p") {
            return std::string();  // unanswered: the wrapper times out
        }
        return inner(chunk);
    });
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock, kUnansweredTimeoutMs);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    alpacacore::vendor::celestron::set_status_poll_paused_for_testing(*driver, true);

    st->reject_stop.store(true);
    CHECK_THROWS_AS(driver->abort_slew(), alpacacore::AlpacaException);
    st->reject_stop.store(false);
    std::string message;
    REQUIRE(read_slewing(*driver, &message) == SlewingRead::Threw);
    REQUIRE(message.find("AbortSlew stop failed") != std::string::npos);

    swallow_pier.store(true);
    CHECK_THROWS_AS(driver->slew_to_coordinates(no_flip_ra_hours(), 20.0), alpacacore::AlpacaException);
    swallow_pier.store(false);
    REQUIRE(st->goto_requests.load() == 0);
    message.clear();
    CHECK(read_slewing(*driver, &message) == SlewingRead::Threw);
    CHECK(message.find("AbortSlew stop failed") != std::string::npos);
    driver->set_connected(false);
}

// FindHome supersedes a GOTO inside its 8 s hold and ends the hold: once the status poll sees the home done, Slewing
// reads false at once, not when the GOTO's hold would have closed.
TEST_CASE("Celestron hold window - FindHome ends a superseded GOTO's hold", "[celestron][telescope][hold-window]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    alpacacore::vendor::celestron::set_status_poll_paused_for_testing(*driver, true);

    const auto start = clock.now();
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(no_flip_ra_hours(), 20.0));
    REQUIRE(wait_until([&] { return st->goto_count.load() > 0; }, 5s));
    REQUIRE(clock.wait_for_waiters(2, std::chrono::seconds(2)));  // the paused poll and the slew body
    clock.advance(std::chrono::seconds(1));
    REQUIRE(clock.wait_for_woken_settled(std::chrono::seconds(2)));
    REQUIRE(driver->get_slewing());

    REQUIRE_NOTHROW(driver->find_home());
    // The superseded body wakes from the claim's cancel and ends; only the paused poll waits then.
    REQUIRE(wait_until([&] { return clock.waiter_count() == 1; }, 2s));
    REQUIRE(driver->get_slewing());  // homing
    // The fake's GOTO does not end at MC_LEVEL_START; the mount that took the home reports no GOTO on L, so the
    // poll's L read below cannot hold Slewing true for the device.
    st->no_motion.store(true);
    REQUIRE(alpacacore::vendor::celestron::poll_status_now_for_testing(*driver));  // MC_LEVEL_DONE answers done
    REQUIRE(driver->get_at_home());
    REQUIRE(clock.now() - start < std::chrono::seconds(8));  // inside the GOTO's hold
    CHECK_FALSE(driver->get_slewing());
    driver->set_connected(false);
}

// FindHome takes over a GOTO inside its 8 s hold. While its MC_LEVEL_START is on the wire (mutex_ free, homing_ not yet
// set) and the superseded body has ended, the GOTO's hold still owns Slewing: a status poll tick in that gap leaves L
// unread, as it does through the rest of the hold, so it cannot publish an idle frame for a GOTO L does not show yet.
// The gap is held open by the fake's MC_LEVEL_START handler, which waits on two signals: the superseded body has
// returned (the slew slot's thread factory), and the gap tick has planned its sample (the after-plan seam).
TEST_CASE("Celestron hold window - FindHome keeps a superseded GOTO's hold while its home command is in flight",
          "[celestron][telescope][hold-window]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    std::atomic<alpacacore::TelescopeDriver*> probe{nullptr};
    std::atomic<bool> polling{false};
    std::atomic<int> l_reads_in_gap_tick{0};
    std::atomic<int> position_reads_in_gap_tick{0};
    std::atomic<bool> body_returned_before_tick{false};
    std::atomic<bool> tick_planned_in_gap{false};
    auto bodies_returned = std::make_shared<std::atomic<int>>(0);
    alpacacore::test::Latch planned;
    std::thread poller;
    std::optional<std::string> poller_error;
    const auto inner = st->responder();
    alpacacore::test::FakeMountServer server([&, inner](const std::string& chunk) {
        if (polling.load() && !chunk.empty()) {
            if (chunk[0] == 'L') {
                ++l_reads_in_gap_tick;
            }
            const bool mc_position =
                chunk.size() >= 8 && chunk[0] == 'P' && static_cast<unsigned char>(chunk[3]) == 0x01;
            if (chunk == "e" || chunk == "E" || mc_position) {
                ++position_reads_in_gap_tick;
            }
        }
        const bool level_start = chunk.size() >= 8 && chunk[0] == 'P' && static_cast<unsigned char>(chunk[2]) == 0x10 &&
                                 static_cast<unsigned char>(chunk[3]) == 0x0B;
        if (auto* driver = probe.exchange(nullptr); driver != nullptr && level_start) {
            // The superseded body wakes from the claim's cancel and returns, so the slot no longer reports it running.
            body_returned_before_tick.store(wait_until([&] { return bodies_returned->load() >= 1; }, 5s));
            polling.store(true);
            poller = std::thread([&, driver] {
                poller_error =
                    thrown_by([&] { (void)alpacacore::vendor::celestron::poll_status_now_for_testing(*driver); });
                polling.store(false);
            });
            // The tick has read its plan with mutex_ free; its exchanges wait for this one to be answered.
            tick_planned_in_gap.store(planned.wait_entered());
            planned.release();
        }
        return inner(chunk);
    });
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    alpacacore::vendor::celestron::set_status_poll_paused_for_testing(*driver, true);
    alpacacore::vendor::celestron::nexstar_seams_for_testing(*driver).slew_spawn.set([bodies_returned](
                                                                                         std::function<void()> body) {
        return std::thread([bodies_returned, body = std::move(body)] {
            body();
            bodies_returned->fetch_add(1);
        });
    });
    alpacacore::vendor::celestron::nexstar_seams_for_testing(*driver).status_poll_after_plan.set([&] {
        if (polling.load()) {
            planned.block();
        }
    });

    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(no_flip_ra_hours(), 20.0));
    REQUIRE(wait_until([&] { return st->goto_count.load() > 0; }, 5s));
    REQUIRE(clock.wait_for_waiters(2, std::chrono::seconds(2)));  // the paused poll and the slew body
    REQUIRE(driver->get_slewing());

    probe.store(driver.get());
    REQUIRE_NOTHROW(driver->find_home());
    REQUIRE(poller.joinable());
    poller.join();
    INFO("poller threw: " << poller_error.value_or(""));
    REQUIRE_FALSE(poller_error.has_value());
    alpacacore::vendor::celestron::nexstar_seams_for_testing(*driver).status_poll_after_plan.set(nullptr);
    REQUIRE(body_returned_before_tick.load());
    REQUIRE(tick_planned_in_gap.load());
    REQUIRE(position_reads_in_gap_tick.load() > 0);  // the gap tick sampled the mount
    CHECK(l_reads_in_gap_tick.load() == 0);
    CHECK(driver->get_slewing());  // homing
    driver->set_connected(false);
}

// FindHome takes over a GOTO inside its 8 s hold and its MC_LEVEL_START goes unanswered: fail_home ends the GOTO's
// hold with the home (decision 0022 rule 2). Slewing raises the stored FindHome error either way, so the status poll is
// where the hold shows: a tick inside the 8 s reads L once the hold is gone, and would leave it unread under the hold.
TEST_CASE("Celestron hold window - a failed FindHome dispatch ends a superseded GOTO's hold",
          "[celestron][telescope][hold-window]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    auto bodies_returned = std::make_shared<std::atomic<int>>(0);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock, kUnansweredTimeoutMs);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    alpacacore::vendor::celestron::set_status_poll_paused_for_testing(*driver, true);
    alpacacore::vendor::celestron::nexstar_seams_for_testing(*driver).slew_spawn.set([bodies_returned](
                                                                                         std::function<void()> body) {
        return std::thread([bodies_returned, body = std::move(body)] {
            body();
            bodies_returned->fetch_add(1);
        });
    });

    const auto start = clock.now();
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(no_flip_ra_hours(), 20.0));
    REQUIRE(wait_until([&] { return st->goto_count.load() > 0; }, 5s));
    REQUIRE(clock.wait_for_waiters(2, std::chrono::seconds(2)));  // the paused poll and the slew body
    REQUIRE(driver->get_slewing());

    st->reject_level_start.store(true);
    require_alpaca_error([&] { driver->find_home(); }, alpacacore::AlpacaError::DriverException);
    // The superseded body wakes from the claim's cancel and returns, so the slot no longer reports it running.
    REQUIRE(wait_until([&] { return bodies_returned->load() >= 1; }, 5s));
    std::string message;
    REQUIRE(read_slewing(*driver, &message) == SlewingRead::Threw);
    CHECK(message.find("FindHome dispatch failed") != std::string::npos);

    const int l_reads_before = st->slew_status_polls.load();
    (void)alpacacore::vendor::celestron::poll_status_now_for_testing(*driver);
    REQUIRE(clock.now() - start < std::chrono::seconds(8));  // inside the GOTO's hold
    CHECK(st->slew_status_polls.load() > l_reads_before);    // the tick's read_slewing gate is open
    driver->set_connected(false);
}

// The pulse position holds (pg_hold_) and one-shot corrections (pg_correction_) close with the pulse that armed them
// (decision 0022 rule 2). The fake's MC_AUX_GUIDE moves nothing, so a correction reads about 4" from the pre-pulse
// value and a hold reads it exactly, while the mount these cases move reads about 0.094 h and 1.4 deg away.
namespace {

struct PrePulsePosition {
    double ra_hours;
    double dec_degrees;
};

PrePulsePosition read_position(alpacacore::TelescopeDriver& driver) {
    return {driver.get_right_ascension(), driver.get_declination()};
}

// Moves the fake's mount and publishes the move with one status tick.
bool move_mount(FakeCelestronHandset& st, alpacacore::TelescopeDriver& driver) {
    st.set_position("13AB0500,21000500#");
    return alpacacore::vendor::celestron::poll_status_now_for_testing(driver);
}

// Both axes serve the moved mount: no correction and no hold left from the pulse.
void check_served_live(alpacacore::TelescopeDriver& driver, const PrePulsePosition& before) {
    CHECK(std::abs(driver.get_declination() - before.dec_degrees) > 1.0);
    CHECK(std::abs(driver.get_right_ascension() - before.ra_hours) > 0.05);
}

}  // namespace

// The reviewer's case: a North pulse whose guide write the mount never answers armed the Dec correction and the RA
// hold before the write. Neither may outlive the failure.
TEST_CASE("Celestron hold window - a failed guide write leaves no position hold or correction",
          "[celestron][telescope][hold-window][pulseguiding]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    std::atomic<bool> swallow_guide{false};
    const auto inner = st->responder();
    alpacacore::test::FakeMountServer server([&, inner](const std::string& chunk) {
        if (swallow_guide.load() && is_guide_command(chunk, 1)) {
            return std::string();  // unanswered: the wrapper times out
        }
        return inner(chunk);
    });
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock, kUnansweredTimeoutMs);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    REQUIRE(driver->get_can_pulse_guide());
    alpacacore::vendor::celestron::set_status_poll_paused_for_testing(*driver, true);

    const auto before = read_position(*driver);
    swallow_guide.store(true);
    CHECK_THROWS_AS(driver->pulse_guide(0, 2000), alpacacore::AlpacaException);  // North, Dec
    swallow_guide.store(false);
    REQUIRE(move_mount(*st, *driver));
    check_served_live(*driver, before);
    driver->set_connected(false);
}

// A failed Dec guide write while an RA pulse runs gives the Dec hold back to the RA pulse that armed it: Dec stays at
// its pre-pulse value for the rest of that pulse, as it would have without the failed call.
TEST_CASE("Celestron hold window - a failed guide write keeps the hold a running pulse armed",
          "[celestron][telescope][hold-window][pulseguiding]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    std::atomic<bool> swallow_guide{false};
    const auto inner = st->responder();
    alpacacore::test::FakeMountServer server([&, inner](const std::string& chunk) {
        if (swallow_guide.load() && is_guide_command(chunk, 1)) {
            return std::string();
        }
        return inner(chunk);
    });
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    REQUIRE(driver->get_can_pulse_guide());
    alpacacore::vendor::celestron::set_status_poll_paused_for_testing(*driver, true);

    const auto before = read_position(*driver);
    REQUIRE_NOTHROW(driver->pulse_guide(2, 5000));  // East, RA: holds Dec for 6.2 s of virtual time
    swallow_guide.store(true);
    CHECK_THROWS_AS(driver->pulse_guide(0, 2000), alpacacore::AlpacaException);  // North, Dec
    swallow_guide.store(false);
    REQUIRE(driver->get_is_pulse_guiding());  // the RA pulse
    REQUIRE(move_mount(*st, *driver));
    CHECK(std::abs(driver->get_declination() - before.dec_degrees) < 1e-9);
    driver->set_connected(false);
}

// AbortSlew ends a pulse, and with it the pulse's correction and its hold on the other axis.
TEST_CASE("Celestron hold window - AbortSlew ends a pulse's position hold and correction",
          "[celestron][telescope][hold-window][pulseguiding]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    REQUIRE(driver->get_can_pulse_guide());
    alpacacore::vendor::celestron::set_status_poll_paused_for_testing(*driver, true);

    const auto before = read_position(*driver);
    REQUIRE_NOTHROW(driver->pulse_guide(0, 2000));  // North, Dec
    REQUIRE_NOTHROW(driver->abort_slew());
    REQUIRE(move_mount(*st, *driver));
    check_served_live(*driver, before);
    driver->set_connected(false);
}

// A reconnect inside a pulse's windows starts with none of them: the new session serves the mount.
TEST_CASE("Celestron hold window - a reconnect ends a pulse's position hold and correction",
          "[celestron][telescope][hold-window][pulseguiding]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    REQUIRE(driver->get_can_pulse_guide());
    alpacacore::vendor::celestron::set_status_poll_paused_for_testing(*driver, true);

    const auto before = read_position(*driver);
    REQUIRE_NOTHROW(driver->pulse_guide(0, 2000));  // North, Dec
    REQUIRE(alpacacore::test::settle_connected(*driver, false, std::chrono::seconds(10)));
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    alpacacore::vendor::celestron::set_status_poll_paused_for_testing(*driver, true);
    REQUIRE(move_mount(*st, *driver));
    check_served_live(*driver, before);
    driver->set_connected(false);
}

// MoveAxis on the pulsed axis ends the pulse: its correction and its hold on the other axis close with its window.
TEST_CASE("Celestron hold window - MoveAxis ends the pulse's position hold and correction",
          "[celestron][telescope][hold-window][pulseguiding]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    REQUIRE(driver->get_can_pulse_guide());
    alpacacore::vendor::celestron::set_status_poll_paused_for_testing(*driver, true);

    const auto before = read_position(*driver);
    REQUIRE_NOTHROW(driver->pulse_guide(0, 2000));  // North, Dec (axis 1)
    REQUIRE_NOTHROW(driver->move_axis(1, 0.0));
    REQUIRE(move_mount(*st, *driver));
    check_served_live(*driver, before);
    driver->set_connected(false);
}

// MoveAxis moving the other axis ends the hold a pulse put on it: RA serves the moving mount while the Dec pulse keeps
// its own correction.
TEST_CASE("Celestron hold window - MoveAxis on the other axis ends the hold a pulse put on it",
          "[celestron][telescope][hold-window][pulseguiding]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    REQUIRE(driver->get_can_pulse_guide());
    alpacacore::vendor::celestron::set_status_poll_paused_for_testing(*driver, true);

    const auto before = read_position(*driver);
    REQUIRE_NOTHROW(driver->pulse_guide(0, 2000));  // North, Dec (axis 1): holds RA
    REQUIRE_NOTHROW(driver->move_axis(0, 0.5));
    REQUIRE(move_mount(*st, *driver));
    CHECK(std::abs(driver->get_right_ascension() - before.ra_hours) > 0.05);
    CHECK(std::abs(driver->get_declination() - before.dec_degrees) < 0.01);  // the Dec pulse's correction
    REQUIRE_NOTHROW(driver->move_axis(0, 0.0));
    driver->set_connected(false);
}

// A pulse whose chunk chain cannot start is stopped after its first chunk: the correction predicted the whole pulse
// and the hold on the other axis was for its length, so both close with the refusal.
TEST_CASE("Celestron hold window - a refused chunk chain leaves no position hold or correction",
          "[celestron][telescope][hold-window][pulseguiding]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    REQUIRE(driver->get_can_pulse_guide());
    alpacacore::vendor::celestron::set_status_poll_paused_for_testing(*driver, true);
    alpacacore::vendor::celestron::nexstar_seams_for_testing(*driver).pulse_spawn.set(
        [](std::function<void()>) -> std::thread {
            throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
        });

    const auto before = read_position(*driver);
    CHECK_THROWS(driver->pulse_guide(0, 5000));  // North, Dec: 5 s needs a chained chunk
    CHECK_FALSE(driver->get_is_pulse_guiding());
    REQUIRE(move_mount(*st, *driver));
    check_served_live(*driver, before);
    driver->set_connected(false);
}

// #2409: the shared landing gate. A GOTO the hand controller reports done but that came to rest far from its target
// (refused, stopped at a limit, never run) is a failure Slewing raises, and the mount is stopped, on the async and the
// blocking slew alike. The fake's landing model keeps the old position (1.75 h, +45 deg) when miss_landing is set.
TEST_CASE("Celestron GOTO - a GOTO that comes to rest far from its target fails through Slewing",
          "[celestron][telescope][async][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock, kUnansweredTimeoutMs);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    const bool reject_stop = GENERATE(false, true);
    st->miss_landing.store(true);
    st->reject_stop.store(reject_stop);
    std::string message;

    SECTION("an async slew") {
        REQUIRE_NOTHROW(driver->slew_to_coordinates_async(no_flip_ra_hours(), 20.0));
        REQUIRE(wait_until([&] { return st->goto_count.load() > 0; }, 5s));
        REQUIRE(advance_until(clock, [&] { return read_slewing(*driver, &message) != SlewingRead::True; }));
        CHECK(read_slewing(*driver, &message) == SlewingRead::Threw);
    }
    SECTION("a blocking slew") {
        CHECK_THROWS_AS(run_virtual(
                            clock, [&] { driver->slew_to_coordinates(no_flip_ra_hours(), 20.0); },
                            [&] { return st->goto_count.load() > 0; }),
                        alpacacore::AlpacaException);
        CHECK(read_slewing(*driver, &message) == SlewingRead::Threw);
    }
    CHECK(message.find("from the target") != std::string::npos);
    if (reject_stop) {
        REQUIRE(wait_until(
            [&] {
                return read_slewing(*driver, &message) == SlewingRead::Threw &&
                       message.find("the mount may still be moving") != std::string::npos;
            },
            5s));
        CHECK(message.find("from the target") != std::string::npos);
        CHECK(st->command_count('M') == 1);
        CHECK(st->cancel_goto_count.load() == 0);
    } else {
        CHECK(st->cancel_goto_count.load() >= 1);
    }
    driver->set_connected(false);
}

// #4147: the landing is judged by its distance on the sky. 60 arcsec of it at Dec 89 is 3438 arcsec of RA angle.
// Falsified by: util::landing_miss_arcsec() returning axis_movement_arcsec().
TEST_CASE("Celestron GOTO - a landing 60 arcsec off on the sky is a landing near the pole too (#4147)",
          "[celestron][telescope][async][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    const double dec = GENERATE(45.0, 89.0);
    const double miss_arcsec = GENERATE(60.0, 700.0);
    CAPTURE(dec, miss_arcsec);
    const double ra = no_flip_ra_hours();
    const double landed_ra =
        std::fmod(ra + miss_arcsec / 3600.0 / 15.0 / std::cos(dec * std::numbers::pi / 180.0), 24.0);
    char at[32];
    std::snprintf(at, sizeof(at), "%06X00,%06X00#", static_cast<unsigned>(std::lround(landed_ra / 24.0 * 16777216.0)),
                  static_cast<unsigned>(std::lround(dec / 360.0 * 16777216.0)));
    st->set_position(at);
    std::string message;
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(ra, dec));
    REQUIRE(wait_until([&] { return st->goto_count.load() > 0; }, 5s));
    SlewingRead last = SlewingRead::True;
    REQUIRE(advance_until(clock, [&] { return (last = read_slewing(*driver, &message)) != SlewingRead::True; }));
    CAPTURE(message);
    if (miss_arcsec > alpacacore::util::kLandingFarMissArcsec) {
        CHECK(last == SlewingRead::Threw);
        CHECK(message.find("from the target") != std::string::npos);
    } else {
        CHECK(last == SlewingRead::False);
    }
    driver->set_connected(false);
}

// #2409: a GOTO the hand controller lands on target is not failed by the gate.
TEST_CASE("Celestron GOTO - a GOTO that comes to rest on its target completes",
          "[celestron][telescope][async][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    SECTION("the async GOTO reports motion before resting") {
        REQUIRE_NOTHROW(driver->slew_to_coordinates_async(no_flip_ra_hours(), 20.0));
        REQUIRE(wait_until([&] { return st->goto_count.load() > 0; }, 5s));
        REQUIRE(advance_until(clock, [&] { return read_slewing(*driver) != SlewingRead::True; }));
    }
    SECTION("a blocking GOTO that never reported motion waits through its start grace") {
        alpacacore::vendor::celestron::set_status_poll_paused_for_testing(*driver, true);
        st->no_motion.store(true);  // the handset answers done even on the first L after the GOTO
        const int status_before = st->slew_status_polls.load();
        std::atomic<bool> done{false};
        std::optional<std::string> error;
        std::thread caller([&] {
            error = thrown_by([&] { driver->slew_to_coordinates(no_flip_ra_hours(), 20.0); });
            done.store(true);
        });
        const auto deadline = Clock::now() + 10s;
        while (!done.load() && Clock::now() < deadline) {
            if (clock.wait_for_waiter_thread(caller.get_id(), 20ms)) {
                clock.advance(200ms);
                clock.wait_for_woken_settled(1s);
            }
        }
        const bool finished = done.load();
        while (!done.load()) {
            clock.advance(125s);
            std::this_thread::sleep_for(1ms);
        }
        caller.join();
        REQUIRE(finished);
        INFO(error.value_or(""));
        REQUIRE_FALSE(error.has_value());
        // A poll every 200 ms through the 2 s grace plus the first poll that can report completion.
        CHECK(st->slew_status_polls.load() - status_before >= 11);
    }
    CHECK(read_slewing(*driver) == SlewingRead::False);
    CHECK(std::abs(driver->get_declination() - 20.0) < 0.1);
    CHECK(st->cancel_goto_count.load() == 0);
    driver->set_connected(false);
}

// #2409: the hand controller answers a GOTO with '#'. Any other reply is not a confirmed GOTO: the slew fails through
// Slewing and the mount is stopped, instead of the driver waiting for a GOTO that may never have started.
TEST_CASE("Celestron GOTO - a GOTO reply other than # is not a confirmed GOTO",
          "[celestron][telescope][async][goto-safety]") {
    auto st = make_handset();
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::celestron::create_celestron_telescope(0, endpoint(server.port()));
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    st->odd_goto_reply.store(true);
    // Slewing raises the failure as soon as fail_slew() stores it, before its stop reaches the mount: the M is held
    // 300 ms so the case waits for it instead of racing it (it failed CI that way on #2909).
    st->stop_gate_ms.store(300);
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(no_flip_ra_hours(), 20.0));
    std::string message;
    REQUIRE(wait_until([&] { return read_slewing(*driver, &message) != SlewingRead::True; }, 10s));
    CHECK(read_slewing(*driver, &message) == SlewingRead::Threw);
    CHECK(message.find("not confirmed") != std::string::npos);
    CHECK(wait_until([&] { return st->cancel_goto_count.load() >= 1; }, 3s));  // the unconfirmed GOTO got a stop
    driver->set_connected(false);
}

// #2409, the shared verified stop: an AbortSlew whose stop the mount ignores is sent again, three stops in all, and
// Slewing then raises util::kStopNotVerifiedText instead of reporting a stopped mount.
TEST_CASE("Celestron AbortSlew - a stop the mount ignores is sent three times and Slewing raises it",
          "[celestron][telescope][async][goto-safety]") {
    const bool retries_answered = GENERATE(false, true);
    std::atomic<int> failed_retries{0};
    const alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Warn, [&](auto level, auto text) {
        if (level == alpacacore::logging::LogLevel::Warn && text.starts_with("AbortSlew: the resent stop failed: "))
            ++failed_retries;
    });
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    st->goto_never_ends.store(true);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock, kUnansweredTimeoutMs);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(no_flip_ra_hours(), 20.0));
    REQUIRE(wait_until([&] { return st->goto_count.load() > 0; }, 5s));
    st->ignore_cancels.store(1000);
    REQUIRE_NOTHROW(driver->abort_slew());
    st->reject_stop.store(!retries_answered);  // the first stop was acknowledged; both retries are still ahead
    std::string message;
    REQUIRE(advance_until(clock, [&] { return read_slewing(*driver, &message) != SlewingRead::True; }));
    CHECK(read_slewing(*driver, &message) == SlewingRead::Threw);
    CHECK(message == std::string(alpacacore::util::kStopNotVerifiedText) + "; tracking may be off");
    CHECK(st->command_count('M') == 3);
    CHECK(st->cancel_goto_count.load() == (retries_answered ? 3 : 1));
    CHECK(failed_retries.load() == (retries_answered ? 0 : 2));
    driver->set_connected(false);
}

TEST_CASE("Celestron NexStar - a refused stop verifier cannot publish a stopped mount",
          "[celestron][telescope][async][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    st->goto_never_ends.store(true);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, 10s));
    driver->slew_to_coordinates_async(no_flip_ra_hours(), 20.0);
    REQUIRE(wait_until([&] { return st->goto_count.load() == 1; }, 5s));
    st->ignore_cancels.store(1000);
    alpacacore::vendor::celestron::nexstar_seams_for_testing(*driver).stop_verify_spawn.set(
        [](std::function<void()>) -> std::thread {
            throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
        });
    REQUIRE_NOTHROW(driver->abort_slew());
    std::string message;
    CHECK(read_slewing(*driver, &message) == SlewingRead::Threw);
    CHECK(message.find("stop check did not start") != std::string::npos);
    CHECK(st->cancel_goto_count.load() == 1);
    driver->set_connected(false);
}

TEST_CASE("Celestron AbortSlew - a lost stop is sent again and the abort verifies",
          "[celestron][telescope][async][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    st->goto_never_ends.store(true);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(no_flip_ra_hours(), 20.0));
    REQUIRE(wait_until([&] { return st->goto_count.load() > 0; }, 5s));
    st->ignore_cancels.store(1);  // the first stop is lost
    REQUIRE_NOTHROW(driver->abort_slew());
    REQUIRE(advance_until(clock, [&] { return read_slewing(*driver) != SlewingRead::True; }));
    CHECK(read_slewing(*driver) == SlewingRead::False);
    CHECK(st->cancel_goto_count.load() == 2);
    driver->set_connected(false);
}

// #2966: the stop check runs on util::run_verified_stop. A stop the hand controller obeys (L reads no GOTO) while the
// position keeps moving is not verified: the stop is sent again, three stops in all, and Slewing raises
// util::kStopNotVerifiedText.
TEST_CASE("Celestron AbortSlew - a stop whose status reads stopped while the position moves is not verified",
          "[celestron][telescope][async][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    st->goto_never_ends.store(true);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(no_flip_ra_hours(), 20.0));
    REQUIRE(wait_until([&] { return st->goto_count.load() > 0; }, 5s));
    st->unsettled.store(true);  // the position moves on every read, the GOTO flag reads stopped after the stop
    REQUIRE_NOTHROW(driver->abort_slew());
    CHECK_FALSE(st->goto_in_progress());
    std::string message;
    REQUIRE(advance_until(clock, [&] { return read_slewing(*driver, &message) != SlewingRead::True; }));
    CHECK(read_slewing(*driver, &message) == SlewingRead::Threw);
    CHECK(message == std::string(alpacacore::util::kStopNotVerifiedText) + "; tracking may be off");
    CHECK(st->cancel_goto_count.load() == 3);
    driver->set_connected(false);
}

// #2409 (handset mount: every Sync bounded, the #2409 Decisions (2026-11-24)): a Sync that would move the pointing more
// than util::kMaxSyncOffsetDegrees from where the mount reports it is refused with InvalidValue and sends nothing.
// The fake reports RA 1.75 h, Dec +45 deg.
TEST_CASE("Celestron Sync - a Sync more than 5 degrees from the mount's position is refused",
          "[celestron][telescope][async][goto-safety]") {
    auto st = make_handset();
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::celestron::create_celestron_telescope(0, endpoint(server.port()));
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    using alpacacore::test::require_alpaca_error;
    require_alpaca_error([&] { driver->sync_to_coordinates(1.75, 51.0); }, alpacacore::AlpacaError::InvalidValue);
    CHECK(st->command_count('s') + st->command_count('S') == 0);
    REQUIRE_NOTHROW(driver->sync_to_coordinates(1.75, 49.0));
    CHECK(st->command_count('s') + st->command_count('S') == 1);
    driver->set_connected(false);
}

// #2642: a configured sync bound refuses a Sync just past it and takes one just inside it.
TEST_CASE("Celestron Sync - a configured 2 degree bound refuses 2.1 degrees and takes 1.9",
          "[celestron][telescope][async][goto-safety][motion-limits]") {
    auto st = make_handset();
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::celestron::create_celestron_telescope(0, endpoint(server.port()));
    driver->set_max_sync_offset_degrees(2.0);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    const double ra = driver->get_right_ascension();
    const double dec = driver->get_declination();
    using alpacacore::test::require_alpaca_error;
    require_alpaca_error([&] { driver->sync_to_coordinates(ra, dec + 2.1); }, alpacacore::AlpacaError::InvalidValue);
    CHECK(st->command_count('s') + st->command_count('S') == 0);
    REQUIRE_NOTHROW(driver->sync_to_coordinates(ra, dec + 1.9));
    CHECK(st->command_count('s') + st->command_count('S') == 1);
    driver->set_connected(false);
}

// #2409 (#2396 AB-10): the motion check and the site or time write are one step to the motion initiators. A GOTO
// started between the check and the write waits for the write; it never reaches the mount first.
TEST_CASE("Celestron site - a GOTO started after the motion check does not reach the mount before the write",
          "[celestron][telescope][async][goto-safety]") {
    auto st = make_handset();
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::celestron::create_celestron_telescope(0, endpoint(server.port()));
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    const int writer = GENERATE(0, 1, 2);
    std::thread slewer;
    std::atomic<bool> fired{false};
    alpacacore::vendor::celestron::nexstar_seams_for_testing(*driver).clock_resync.set(
        [&](alpacacore::vendor::celestron::ClockResyncStep step) {
            if (step != alpacacore::vendor::celestron::ClockResyncStep::ClientWriting || fired.exchange(true)) return;
            slewer = std::thread([&] {
                try {
                    driver->slew_to_coordinates_async(no_flip_ra_hours(), 20.0);
                } catch (...) {  // NOLINT(bugprone-empty-catch): the ledger below is the check
                }
            });
            (void)wait_until([&] { return st->goto_count.load() > 0; }, 1500ms);
        });
    if (writer == 0) REQUIRE_NOTHROW(driver->set_site_latitude(10.0));
    if (writer == 1) REQUIRE_NOTHROW(driver->set_site_longitude(10.0));
    if (writer == 2) REQUIRE_NOTHROW(driver->set_utc_date(std::chrono::system_clock::now()));
    REQUIRE(fired.load());
    slewer.join();
    alpacacore::vendor::celestron::nexstar_seams_for_testing(*driver).clock_resync.set(nullptr);
    CHECK(st->goto_count_at_write.load() == 0);                          // the write reached the mount before the GOTO
    CHECK(wait_until([&] { return st->goto_count.load() > 0; }, 5s));    // and the GOTO went out after it
    driver->set_connected(false);
}

// #2409: the site and time writes are refused while a Park or a FindHome the driver started runs.
TEST_CASE("Celestron site - site and time writes are refused during a Park and a FindHome",
          "[celestron][telescope][async][goto-safety]") {
    auto st = make_handset();
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::celestron::create_celestron_telescope(0, endpoint(server.port()));
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    using alpacacore::test::require_alpaca_error;
    const auto writes_refused = [&] {
        const int before = st->command_count('W') + st->command_count('H');
        require_alpaca_error([&] { driver->set_site_latitude(10.0); }, alpacacore::AlpacaError::InvalidOperation);
        require_alpaca_error([&] { driver->set_site_longitude(10.0); }, alpacacore::AlpacaError::InvalidOperation);
        require_alpaca_error([&] { driver->set_utc_date(std::chrono::system_clock::now()); },
                             alpacacore::AlpacaError::InvalidOperation);
        return st->command_count('W') + st->command_count('H') == before;
    };

    SECTION("a Park") {
        select_current_park_side(*driver, *st);
        st->goto_never_ends.store(true);
        REQUIRE_NOTHROW(driver->park());
        REQUIRE(wait_until([&] { return st->goto_count.load() > 0; }, 5s));
        CHECK(writes_refused());
        st->goto_never_ends.store(false);
    }
    SECTION("a FindHome") {
        st->hold_home.store(true);
        REQUIRE_NOTHROW(driver->find_home());
        CHECK(writes_refused());
        st->hold_home.store(false);
    }
    driver->set_connected(false);
}

// #2409, the AbortSlew siblings: a MoveAxis(axis, 0) during a GOTO (#2458) and an Unpark during a Park send the same
// stops as AbortSlew, so they go through the same verified stop. Takes the mount with `takeover` once the held GOTO
// (a slew, or the park's) is on the wire and the mount ignores `ignored` cancels.
namespace {
void stop_sibling_after_held_goto(alpacacore::test::FakeTaskClock& clock, FakeCelestronHandset& st,
                                  alpacacore::TelescopeDriver& driver, bool park, int ignored) {
    st.goto_never_ends.store(true);
    if (park) {
        select_current_park_side(driver, st);
        REQUIRE_NOTHROW(driver.park());
    } else {
        REQUIRE_NOTHROW(driver.slew_to_coordinates_async(no_flip_ra_hours(), 20.0));
    }
    REQUIRE(wait_until([&] { return st.goto_count.load() > 0; }, 5s));
    st.ignore_cancels.store(ignored);
    if (park) {
        REQUIRE_NOTHROW(driver.unpark());
    } else {
        REQUIRE_NOTHROW(driver.move_axis(0, 0.0));
    }
    REQUIRE(advance_until(clock, [&] { return read_slewing(driver) != SlewingRead::True; }));
}
}  // namespace

TEST_CASE("Celestron MoveAxis - a stop during a GOTO the mount ignores is sent three times and Slewing raises it",
          "[celestron][telescope][async][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    stop_sibling_after_held_goto(clock, *st, *driver, false, 1000);
    std::string message;
    CHECK(read_slewing(*driver, &message) == SlewingRead::Threw);
    CHECK(message == std::string(alpacacore::util::kStopNotVerifiedText) + "; tracking may be off");
    CHECK(st->cancel_goto_count.load() == 3);
    driver->set_connected(false);
}

TEST_CASE("Celestron MoveAxis - a lost stop during a GOTO is sent again and verifies",
          "[celestron][telescope][async][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    stop_sibling_after_held_goto(clock, *st, *driver, false, 1);
    CHECK(read_slewing(*driver) == SlewingRead::False);
    CHECK(st->cancel_goto_count.load() == 2);
    driver->set_connected(false);
}

TEST_CASE("Celestron Unpark - a stop of a Park the mount ignores is sent three times and Slewing raises it",
          "[celestron][telescope][async][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    stop_sibling_after_held_goto(clock, *st, *driver, true, 1000);
    std::string message;
    CHECK(read_slewing(*driver, &message) == SlewingRead::Threw);
    CHECK(message == std::string(alpacacore::util::kStopNotVerifiedText) + "; tracking may be off");
    CHECK(st->cancel_goto_count.load() == 3);
    CHECK_FALSE(driver->get_at_park());
    driver->set_connected(false);
}

TEST_CASE("Celestron Unpark - a lost stop of a Park is sent again and verifies",
          "[celestron][telescope][async][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    stop_sibling_after_held_goto(clock, *st, *driver, true, 1);
    CHECK(read_slewing(*driver) == SlewingRead::False);
    CHECK(st->cancel_goto_count.load() == 2);
    CHECK_FALSE(driver->get_at_park());
    driver->set_connected(false);
}

// #2409 (#575 race, found on arm64 CI): a GOTO the mount refused never moved it. When AbortSlew, a MoveAxis(axis, 0)
// or an Unpark lands while the failed body is still inside its own failure stops (the fake answers that first cancel
// late, so the window is always hit), the stop it sends is not a stop of motion and must not start the verified stop:
// Slewing reads false at once, as #575 expects.
namespace {
SlewingRead after_failed_goto_then(const std::function<void(alpacacore::TelescopeDriver&)>& start,
                                   const std::function<void(alpacacore::TelescopeDriver&)>& takeover,
                                   FakeCelestronHandset& st, alpacacore::TelescopeDriver& driver) {
    st.reject_goto.store(true);
    st.stop_gate_ms.store(800);  // under the 1 s reply timeout: the failure stop is acknowledged, late
    REQUIRE_NOTHROW(start(driver));
    REQUIRE(wait_until([&] { return read_slewing(driver) == SlewingRead::Threw; }, 10s));
    // The handset counts M only after its reply delay. Start the takeover as soon as M enters the delay, while
    // the failed body has released its state lock and still owns the wire exchange.
    REQUIRE(wait_until([&] { return st.stop_gate_entered.load() != 0; }, 2s));
    REQUIRE(st.stop_gate_left.load() == 0);
    REQUIRE_NOTHROW(takeover(driver));
    return read_slewing(driver);
}
}  // namespace

TEST_CASE("Celestron AbortSlew - after a refused GOTO, an AbortSlew during its failure stop reads stopped at once",
          "[celestron][telescope][async][goto-safety]") {
    auto st = make_handset();
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::celestron::create_celestron_telescope(0, endpoint(server.port()));
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    CHECK(after_failed_goto_then([](auto& d) { d.slew_to_coordinates_async(no_flip_ra_hours(), 20.0); },
                                 [](auto& d) { d.abort_slew(); }, *st, *driver) == SlewingRead::False);
    driver->set_connected(false);
}

TEST_CASE("Celestron MoveAxis - after a refused GOTO, a stop during its failure stop reads stopped at once",
          "[celestron][telescope][async][goto-safety]") {
    auto st = make_handset();
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::celestron::create_celestron_telescope(0, endpoint(server.port()));
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    CHECK(after_failed_goto_then([](auto& d) { d.slew_to_coordinates_async(no_flip_ra_hours(), 20.0); },
                                 [](auto& d) { d.move_axis(0, 0.0); }, *st, *driver) == SlewingRead::False);
    driver->set_connected(false);
}

TEST_CASE("Celestron Unpark - after a refused park GOTO, an Unpark during its failure stop reads stopped at once",
          "[celestron][telescope][async][goto-safety]") {
    auto st = make_handset();
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::celestron::create_celestron_telescope(0, endpoint(server.port()));
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    select_current_park_side(*driver, *st);
    CHECK(after_failed_goto_then([](auto& d) { d.park(); }, [](auto& d) { d.unpark(); }, *st, *driver) ==
          SlewingRead::False);
    driver->set_connected(false);
}

// #2409: the pass-through motor GOTO (MC_GOTO_FAST, used with no hand controller and for a forced flip) is acknowledged
// with '#' alone too; any other reply is not a confirmed GOTO.
TEST_CASE("Celestron GOTO - a motor-controller GOTO reply other than # is not a confirmed GOTO",
          "[celestron][telescope][async][goto-safety]") {
    auto st = make_handset();
    st->firmware_major.store(0);
    st->firmware_minor.store(0);  // no usable HC: the slew uses MC_GOTO_FAST
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::celestron::create_celestron_telescope(0, endpoint(server.port()));
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    st->odd_goto_reply.store(true);
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(no_flip_ra_hours(), 20.0));
    std::string message;
    REQUIRE(wait_until([&] { return read_slewing(*driver, &message) != SlewingRead::True; }, 10s));
    CHECK(read_slewing(*driver, &message) == SlewingRead::Threw);
    CHECK(message.find("not confirmed") != std::string::npos);
    CHECK(wait_until([&] { return st->cancel_goto_count.load() >= 1; }, 3s));  // the unconfirmed GOTO got a stop
    driver->set_connected(false);
}

// #2409: the landing gate waits for the mount to come to rest, but not past the 120 s slew timeout: a mount that never
// holds still after its GOTO flag dropped fails through Slewing.
TEST_CASE("Celestron GOTO - a mount that never comes to rest after its GOTO fails at the 120 s timeout",
          "[celestron][telescope][async][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(no_flip_ra_hours(), 20.0));
    REQUIRE(wait_until([&] { return st->goto_count.load() > 0; }, 5s));
    st->unsettled.store(true);
    const auto started = clock.now();
    REQUIRE(advance_until(clock, [&] { return st->cancel_goto_count.load() > 0; }, std::chrono::seconds(1)));
    CHECK(clock.now() - started <= std::chrono::seconds(125));
    st->unsettled.store(false);  // the mount holds still after the stop, so the stop verifies (#2699)
    std::string message;
    REQUIRE(advance_until(clock, [&] { return read_slewing(*driver, &message) != SlewingRead::True; }));
    CHECK(read_slewing(*driver, &message) == SlewingRead::Threw);
    CHECK(message.find("did not come to rest") != std::string::npos);
    CHECK(st->cancel_goto_count.load() == 1);
    driver->set_connected(false);
}

// #2699: the 120 s slew deadline's stop is verified (start_stop_check(), util::run_verified_stop()). A cancel the
// hand controller answers while the GOTO runs on is sent again, three stops in all, and Slewing then raises
// util::kStopNotVerifiedText behind the timeout.
TEST_CASE("Celestron async - a slew deadline stop the mount ignores raises the not-verified text",
          "[celestron][telescope][async][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    st->goto_never_ends.store(true);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(no_flip_ra_hours(), 20.0));
    REQUIRE(wait_until([&] { return st->goto_count.load() > 0; }, 5s));
    st->ignore_cancels.store(100);  // every cancel is answered, and the GOTO runs on
    const auto started = clock.now();
    REQUIRE(advance_until(clock, [&] { return st->cancel_goto_count.load() > 0; }));
    CHECK(clock.now() - started <= std::chrono::seconds(125));  // the 120 s deadline, not a longer one
    std::string message;
    CHECK(advance_until(clock, [&] {
        return read_slewing(*driver, &message) == SlewingRead::Threw &&
               message.find(alpacacore::util::kStopNotVerifiedText) != std::string::npos;
    }));
    CHECK(message.find("Slew timed out after 120s") == 0);  // the failure stays first
    CHECK(st->cancel_goto_count.load() == 3);  // the guard's three stops, no endless retry
    st->ignore_cancels.store(0);
    driver->set_connected(false);
}

// #4122: a guide pulse is short and ends by itself. AbortSlew stops it and checks the stop, but the next Connect sends
// no stop for it: that could end a slew that another client started since. Any motion with the pulse still owes it.
TEST_CASE("Celestron AbortSlew - the next Connect sends no stop for a guide pulse alone (#4122)",
          "[celestron][telescope][async][pulseguiding][goto-safety]") {
    enum class With : std::uint8_t { Nothing, SecondAbort, Jog, OtherClientsGoto, MotionPastCheck };
    const auto with =
        GENERATE(With::Nothing, With::SecondAbort, With::Jog, With::OtherClientsGoto, With::MotionPastCheck);
    CAPTURE(with);
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    st->goto_never_ends.store(true);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    if (with == With::OtherClientsGoto) {
        st->goto_seen.store(true);  // sent by the hand controller: only the status poll shows it
        REQUIRE(advance_until(
            clock, [&] { return read_slewing(*driver) == SlewingRead::True; }, std::chrono::milliseconds(250)));
    }
    REQUIRE_NOTHROW(driver->pulse_guide(2, 6000));
    REQUIRE(driver->get_is_pulse_guiding());
    if (with == With::Jog) REQUIRE_NOTHROW(driver->move_axis(1, 1.0));
    if (with == With::MotionPastCheck) {
        st->goto_seen.store(true);
        st->ignore_cancels.store(100);
    }
    const int before = st->cancel_goto_count.load();
    REQUIRE_NOTHROW(driver->abort_slew());
    CHECK(st->cancel_goto_count.load() == before + 1);
    CHECK(driver->get_slewing());  // the stop is checked, also when only a pulse ran
    if (with == With::SecondAbort) {
        REQUIRE_NOTHROW(driver->abort_slew());
        CHECK(driver->get_slewing());
    }
    if (with == With::MotionPastCheck) {
        REQUIRE(advance_until(
            clock, [&] { return read_slewing(*driver) == SlewingRead::Threw; }, std::chrono::milliseconds(250)));
    }
    driver->set_connected(false);
    st->ignore_cancels.store(0);
    const int stops = st->cancel_goto_count.load();
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    const bool owed = with == With::Jog || with == With::OtherClientsGoto || with == With::MotionPastCheck;
    CHECK(st->cancel_goto_count.load() == stops + (owed ? 1 : 0));
    driver->set_connected(false);
}

// #4029: a client that disconnects while the stop of a deadline is still on the wire ends the body before its check.
TEST_CASE("Celestron async - a Disconnect during the stop of a deadline leaves the stop to the next Connect",
          "[celestron][telescope][async][goto-safety]") {
    const bool park = GENERATE(false, true);
    CAPTURE(park);
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    st->goto_never_ends.store(true);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    if (park) {
        select_current_park_side(*driver, *st);
        REQUIRE_NOTHROW(driver->park());
    } else {
        REQUIRE_NOTHROW(driver->slew_to_coordinates_async(no_flip_ra_hours(), 20.0));
    }
    REQUIRE(wait_until([&] { return st->goto_count.load() > 0; }, 5s));
    st->ignore_cancels.store(1);
    st->stop_gate_ms.store(800);  // under the 1 s reply timeout: the stop is answered, late
    REQUIRE(advance_until(clock, [&] { return st->stop_gate_entered.load() != 0; }));
    driver->set_connected(false);
    st->stop_gate_ms.store(0);
    const int stops = st->cancel_goto_count.load();
    REQUIRE(stops == 1);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    CHECK(st->cancel_goto_count.load() == stops + 1);
    driver->set_connected(false);
}

// #4029: the time limit of one axis verifies that axis only. The lost AbortSlew was for both.
TEST_CASE("Celestron async - a verified time limit of one axis keeps the lost stop of both axes owed (#4029)",
          "[celestron][telescope][async][goto-safety]") {
    LostStopRig rig;
    rig.driver->set_move_axis_time_limit(10s);
    REQUIRE_NOTHROW(rig.driver->move_axis(0, 1.0));
    rig.driver->set_move_axis_time_limit(300s);
    REQUIRE_NOTHROW(rig.driver->move_axis(1, 1.0));
    rig.st->reject_stop.store(true);
    REQUIRE(thrown_by([&] { rig.driver->abort_slew(); }));
    std::string message;
    REQUIRE(advance_until(rig.clock, [&] {
        return read_slewing(*rig.driver, &message) == SlewingRead::Threw &&
               message.find("the driver stopped it") != std::string::npos;
    }));
    rig.driver->set_connected(false);
    rig.st->reject_stop.store(false);
    REQUIRE(rig.st->cancel_goto_count.load() == 0);
    REQUIRE(alpacacore::test::settle_connected(*rig.driver, true, 10s));
    CHECK(rig.st->cancel_goto_count.load() == 1);
}

// #4029: the mount took the GOTO, and lost its reply and the driver's stop. The Disconnect comes during that stop.
TEST_CASE(
    "Celestron async - a Disconnect during a failure stop that is lost leaves the stop to the next Connect (#4029)",
    "[celestron][telescope][async][goto-safety]") {
    const bool park = GENERATE(false, true);
    CAPTURE(park);
    LostStopRig rig;
    rig.lose_goto_reply = true;
    rig.st->reject_stop.store(true);
    if (park) {
        rig.start_park();
    } else {
        rig.start_goto();
    }
    REQUIRE(wait_until([&] { return rig.lost_stops.load() > 0; }, 5s));
    rig.driver->set_connected(false);
    rig.lose_goto_reply = false;
    rig.st->reject_stop.store(false);
    REQUIRE(rig.st->cancel_goto_count.load() == 0);
    REQUIRE(alpacacore::test::settle_connected(*rig.driver, true, 10s));
    CHECK(rig.st->cancel_goto_count.load() == 1);
}

// #4029: the mount may have taken a GOTO whose reply was lost, so the stop from before it is not for that GOTO. The
// Disconnect takes the mount from the body, which then sends no stop of its own.
TEST_CASE("Celestron async - a GOTO whose reply was lost gets no older stop from the next Connect (#4029)",
          "[celestron][telescope][async][goto-safety]") {
    LostStopRig rig;
    rig.start_goto();
    REQUIRE_NOTHROW(rig.driver->abort_slew());  // no check verifies it: the clock stands
    rig.lose_goto_reply = true;
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(no_flip_ra_hours(), 30.0));
    REQUIRE(wait_until([&] { return rig.st->goto_count.load() == 2; }, 5s));
    rig.driver->set_connected(false);
    if (rig.st->cancel_goto_count.load() != 1) return;  // a slow host: the body gave up first and sent its own stop
    REQUIRE(alpacacore::test::settle_connected(*rig.driver, true, 10s));
    CHECK(rig.st->cancel_goto_count.load() == 1);
}

// #4029: a refused GOTO ends the check of the AbortSlew before it with no verdict. The mount is at rest all the same.
TEST_CASE("Celestron async - polls after a refused GOTO end the stop that the mount obeyed (#4029)",
          "[celestron][telescope][async][goto-safety]") {
    const bool first_stop_lost = GENERATE(false, true);  // then the answered stops after it set the time of the record
    CAPTURE(first_stop_lost);
    LostStopRig rig;
    rig.start_goto();
    if (first_stop_lost) {
        rig.with_stops_lost([&] { rig.driver->abort_slew(); });
    } else {
        REQUIRE_NOTHROW(rig.driver->abort_slew());  // no check verifies it: the clock stands
    }
    rig.st->reject_goto.store(true);
    rig.refuse_goto = true;
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(no_flip_ra_hours(), 30.0));
    REQUIRE(wait_until([&] { return read_slewing(*rig.driver) == SlewingRead::Threw; }, 5s));
    (void)advance_until(rig.clock, [] { return false; }, 10s);
    const int stops = rig.st->cancel_goto_count.load();
    rig.driver->set_connected(false);
    REQUIRE(alpacacore::test::settle_connected(*rig.driver, true, 10s));
    CHECK(rig.st->cancel_goto_count.load() == stops);
}

TEST_CASE("Celestron sync slew - a 120 s deadline stop the mount ignores raises the not-verified text",
          "[celestron][telescope][async][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    st->goto_never_ends.store(true);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    st->ignore_cancels.store(100);  // every cancel is answered, and the GOTO runs on
    std::string thrown;
    try {
        run_virtual(
            clock, [&] { driver->slew_to_coordinates(no_flip_ra_hours(), 20.0); },
            [&] { return st->goto_count.load() > 0; });
    } catch (const alpacacore::AlpacaException& ex) {
        thrown = ex.what();
    }
    CHECK(thrown.find("Slew timed out") != std::string::npos);
    std::string message;
    CHECK(advance_until(clock, [&] {
        return read_slewing(*driver, &message) == SlewingRead::Threw &&
               message.find(alpacacore::util::kStopNotVerifiedText) != std::string::npos;
    }));
    CHECK(message.find("Slew timed out after 120s") == 0);  // the failure stays first
    CHECK(st->cancel_goto_count.load() == 3);  // the guard's three stops, no endless retry
    st->ignore_cancels.store(0);
    driver->set_connected(false);
}

// #2699: the landing gate's "did not come to rest within 120s" is the same deadline, so its stop is verified too: a
// mount that keeps moving through the answered cancel gets three stops, and Slewing raises util::kStopNotVerifiedText
// too.
TEST_CASE("Celestron async - a mount that never comes to rest gets a verified stop",
          "[celestron][telescope][async][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(no_flip_ra_hours(), 20.0));
    REQUIRE(wait_until([&] { return st->goto_count.load() > 0; }, 5s));
    st->unsettled.store(true);  // the position drifts through every cancel
    std::string message;
    CHECK(advance_until(clock, [&] {
        return read_slewing(*driver, &message) == SlewingRead::Threw &&
               message.find(alpacacore::util::kStopNotVerifiedText) != std::string::npos;
    }));
    CHECK(message.find("Slew did not come to rest within 120s") == 0);  // the failure stays first
    CHECK(st->cancel_goto_count.load() == 3);  // the guard's three stops, no endless retry
    st->unsettled.store(false);
    driver->set_connected(false);
}

TEST_CASE("Celestron sync slew - a mount that never comes to rest gets a verified stop",
          "[celestron][telescope][async][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    st->unsettled.store(true);  // the position drifts through the GOTO and every cancel
    std::string thrown;
    try {
        run_virtual(
            clock, [&] { driver->slew_to_coordinates(no_flip_ra_hours(), 20.0); },
            [&] { return st->goto_count.load() > 0; });
    } catch (const alpacacore::AlpacaException& ex) {
        thrown = ex.what();
    }
    CHECK(thrown.find("did not come to rest") != std::string::npos);
    std::string message;
    CHECK(advance_until(clock, [&] {
        return read_slewing(*driver, &message) == SlewingRead::Threw &&
               message.find(alpacacore::util::kStopNotVerifiedText) != std::string::npos;
    }));
    CHECK(message.find("Slew did not come to rest within 120s") == 0);  // the failure stays first
    CHECK(st->cancel_goto_count.load() == 3);  // the guard's three stops, no endless retry
    st->unsettled.store(false);
    driver->set_connected(false);
}

// #2409: a blocking slew whose landing reads fail reports that failure, keeps it for Slewing and stops the mount.
TEST_CASE("Celestron sync slew - a failed landing read fails the slew and Slewing raises it",
          "[celestron][telescope][async][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock, kUnansweredTimeoutMs);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    const bool transport_error = GENERATE(false, true);
    std::atomic<bool> inject_read_error{false};
    const alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Warn, [&](auto, auto message) {
        if (inject_read_error.load() && message.starts_with("get_ra_dec_raw("))
            throw std::runtime_error("scripted coordinate read failure");
    });
    std::string thrown;
    try {
        run_virtual(
            clock,
            [&] {
                st->reject_positions.store(false);
                driver->slew_to_coordinates(no_flip_ra_hours(), 20.0);
            },
            [&] {
                if (st->goto_count.load() == 0) return false;
                if (transport_error)
                    inject_read_error.store(true);
                else
                    st->reject_positions.store(true);
                return true;
            });
    } catch (const alpacacore::AlpacaException& ex) {
        thrown = ex.what();
    }
    inject_read_error.store(false);
    st->reject_positions.store(false);
    if (transport_error) CHECK(thrown.find("scripted coordinate read failure") != std::string::npos);
    CHECK(thrown.find("Slew completion handling failed") != std::string::npos);
    std::string message;
    CHECK(read_slewing(*driver, &message) == SlewingRead::Threw);
    CHECK(message.find("Slew completion handling failed") != std::string::npos);
    CHECK(st->cancel_goto_count.load() >= 1);
    driver->set_connected(false);
}

// #2409 (review): a mount with no reference at power-up (no hand controller, so arbitrary motor counts, or a hand
// controller that reports itself unaligned) cannot slew until a Sync opens the slew-safety gate, so its first Sync of
// the session is not bounded: it sets the reference. Every later Sync, and every Sync of an aligned hand controller,
// is bounded. The fake reports RA 1.75 h, Dec +45 deg; (3.75 h, +15 deg) is about 38 deg away, (1.75 h, +15 deg) 30.
namespace {
int motor_sync_count(FakeCelestronHandset& st) {  // MC_SET_POSITION (0x04) on either motor
    std::lock_guard<std::mutex> lock(st.command_mutex);
    return static_cast<int>(std::count_if(st.commands.begin(), st.commands.end(), [](const std::string& c) {
        return c.size() >= 4 && c[0] == 'P' && static_cast<unsigned char>(c[3]) == 0x04;
    }));
}
}  // namespace

TEST_CASE("Celestron Sync - a missing or malformed alignment answer keeps the first Sync bounded",
          "[celestron][telescope][async][goto-safety]") {
    const bool missing = GENERATE(false, true);
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    const auto answer = st->responder();
    alpacacore::test::FakeMountServer server([&](const std::string& command) {
        if (command == "J") return missing ? std::string{} : std::string("?#");
        return answer(command);
    });
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::celestron::create_celestron_telescope(0, endpoint(server.port(), 250));
    REQUIRE(alpacacore::test::settle_connected(*driver, true, 10s));
    alpacacore::vendor::celestron::set_status_poll_paused_for_testing(*driver, true);
    const double ra = driver->get_right_ascension();
    const double dec = driver->get_declination();
    std::string reason;
    const auto code = alpacacore::test::error_code_of([&] { driver->sync_to_coordinates(3.75, 15.0); }, &reason);
    CHECK(code == alpacacore::AlpacaError::InvalidValue);
    CHECK(st->command_count('s') + st->command_count('S') == 0);
    CHECK(driver->get_right_ascension() == Catch::Approx(ra));
    CHECK(driver->get_declination() == Catch::Approx(dec));
    CHECK(alpacacore::test::error_code_of([&] { driver->slew_to_coordinates_async(no_flip_ra_hours(), 20.0); }) ==
          alpacacore::AlpacaError::InvalidOperation);
    CHECK(st->goto_count.load() == 0);
    REQUIRE_NOTHROW(driver->sync_to_coordinates(ra, dec));
    CHECK(st->command_count('s') + st->command_count('S') == 1);
    driver->set_connected(false);
}

TEST_CASE("Celestron Sync - with no hand controller the first Sync is not bounded and a slew then works",
          "[celestron][telescope][async][goto-safety]") {
    auto st = make_handset();
    st->firmware_major.store(0);
    st->firmware_minor.store(0);  // no usable HC: the Sync writes the motor positions
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::celestron::create_celestron_telescope(0, endpoint(server.port()));
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    REQUIRE_NOTHROW(driver->sync_to_coordinates(3.75, 15.0));
    CHECK(motor_sync_count(*st) == 2);
    CHECK_NOTHROW(driver->slew_to_coordinates_async(no_flip_ra_hours(), 20.0));
    driver->set_connected(false);
}

TEST_CASE("Celestron NexStar - without a handset a blocking slew and Park dispatch and read both motors",
          "[celestron][telescope][async][goto-safety]") {
    const bool park = GENERATE(false, true);
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    st->firmware_major.store(0);
    st->firmware_minor.store(0);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, 10s));
    alpacacore::vendor::celestron::set_status_poll_paused_for_testing(*driver, true);
    driver->sync_to_coordinates(3.75, 15.0);
    const int hc_before = st->command_count('L');
    const int done_before = st->slew_done_count.load();
    if (park) {
        driver->set_park();
        driver->park();
        REQUIRE(wait_until([&] { return st->goto_count.load() == 2; }, 5s));
        REQUIRE(advance_until(clock, [&] { return driver->get_at_park(); }));
    } else {
        run_virtual(clock, [&] { driver->slew_to_coordinates(4.5, 26.0); }, [&] { return st->goto_count.load() == 2; });
        CHECK(driver->get_right_ascension() == Catch::Approx(4.5).margin(0.001));
        CHECK(driver->get_declination() == Catch::Approx(26.0).margin(0.001));
    }
    CHECK_FALSE(driver->get_slewing());
    CHECK(st->slew_done_count.load() >= done_before + 2);
    CHECK(st->command_count('L') == hc_before);
    std::array<int, 2> gotos{};
    {
        std::lock_guard<std::mutex> lock(st->command_mutex);
        for (const auto& command : st->commands) {
            if (command.size() != 8 || command[0] != 'P' || command[3] != 0x02) continue;
            if (command[2] == 0x10) ++gotos[0];
            if (command[2] == 0x11) ++gotos[1];
        }
    }
    CHECK(gotos == std::array<int, 2>{1, 1});
    driver->set_connected(false);
}

TEST_CASE("Celestron Sync - on an unaligned hand controller the first Sync is not bounded and a slew then works",
          "[celestron][telescope][async][goto-safety]") {
    auto st = make_handset();
    st->aligned.store(false);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::celestron::create_celestron_telescope(0, endpoint(server.port()));
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    using alpacacore::test::require_alpaca_error;
    require_alpaca_error([&] { driver->slew_to_coordinates_async(no_flip_ra_hours(), 20.0); },
                         alpacacore::AlpacaError::InvalidOperation);  // no reference yet: the gate refuses
    REQUIRE_NOTHROW(driver->sync_to_coordinates(3.75, 15.0));
    CHECK(st->command_count('s') + st->command_count('S') == 1);
    CHECK_NOTHROW(driver->slew_to_coordinates_async(no_flip_ra_hours(), 20.0));
    driver->set_connected(false);
}

TEST_CASE("Celestron NexStar - a disconnect at the session gate cancels a queued Connect before the handshake",
          "[celestron][telescope][async]") {
    auto st = make_handset();
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::celestron::create_celestron_telescope(0, endpoint(server.port()));
    std::atomic<bool> started{false};
    bool connecting = false;
    using alpacacore::vendor::celestron::ClockResyncStep;
    alpacacore::vendor::celestron::nexstar_seams_for_testing(*driver).clock_resync.set([&](ClockResyncStep step) {
        if (step != ClockResyncStep::Gated || started.exchange(true)) return;
        driver->connect();
        connecting = driver->get_connecting();
    });
    driver->set_connected(false);
    REQUIRE(connecting);
    REQUIRE(wait_until([&] { return !driver->get_connecting(); }, 5s));
    alpacacore::vendor::celestron::nexstar_seams_for_testing(*driver).clock_resync.set({});
    CHECK_FALSE(driver->get_connected());
    CHECK(st->requests.load() == 0);
}

TEST_CASE("Celestron NexStar - SlewToTargetAsync dispatches the saved target", "[celestron][telescope][async]") {
    auto st = make_handset();
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::celestron::create_celestron_telescope(0, endpoint(server.port()));
    REQUIRE(alpacacore::test::settle_connected(*driver, true, 10s));
    const auto ra = no_flip_ra_hours();
    driver->set_target_right_ascension(ra);
    driver->set_target_declination(20.0);
    driver->slew_to_target_async();
    REQUIRE(wait_until([&] { return !st->goto_text().empty(); }, 5s));
    CHECK(driver->get_target_right_ascension() == ra);
    CHECK(driver->get_target_declination() == 20.0);
    driver->set_connected(false);
}

TEST_CASE("Celestron Sync - an aligned hand controller bounds even its first Sync",
          "[celestron][telescope][async][goto-safety]") {
    auto st = make_handset();
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::celestron::create_celestron_telescope(0, endpoint(server.port()));
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    using alpacacore::test::require_alpaca_error;
    require_alpaca_error([&] { driver->sync_to_coordinates(3.75, 15.0); }, alpacacore::AlpacaError::InvalidValue);
    CHECK(st->command_count('s') + st->command_count('S') == 0);
    driver->set_connected(false);
}

TEST_CASE("Celestron Sync - after the unbounded first Sync of an unaligned mount the next Sync is bounded",
          "[celestron][telescope][async][goto-safety]") {
    auto st = make_handset();
    st->aligned.store(false);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::celestron::create_celestron_telescope(0, endpoint(server.port()));
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    using alpacacore::test::require_alpaca_error;
    REQUIRE_NOTHROW(driver->sync_to_coordinates(3.75, 15.0));
    require_alpaca_error([&] { driver->sync_to_coordinates(1.75, 15.0); }, alpacacore::AlpacaError::InvalidValue);
    CHECK(st->command_count('s') + st->command_count('S') == 1);
    driver->set_connected(false);
}

// #2818: CommandBlind, CommandBool and CommandString send only a read on the NexStar allow-list unless the device's
// "Allow raw motion commands" setting is on, whatever `raw` says. A GOTO, a motor move, a site write and a time write
// are refused with InvalidOperation before any byte goes out. The status poll sends its own reads, so the cases count
// the commands themselves, not the fake's requests.
namespace {
const std::string kRawGoto = "r12AB0500,20000500";                      // precise RA/Dec GOTO
const std::string kRawMove("P\x02\x10\x24\x09\x00\x00\x00", 8);         // RA motor, fixed-rate move at rate 9
const std::string kRawSetSite("W\x28\x00\x00\x00\x4B\x00\x00\x01", 9);  // 40 N, 75 W
const std::string kRawSetTime("H\x0C\x00\x00\x01\x01\x1A\x00\x00", 9);  // 12:00:00 1 Jan 2026 UTC

int exact_command_count(FakeCelestronHandset& st, const std::string& command) {
    std::lock_guard<std::mutex> lock(st.command_mutex);
    return static_cast<int>(std::count(st.commands.begin(), st.commands.end(), command));
}

// Each Command* member, with raw true and false.
std::vector<std::function<void(alpacacore::TelescopeDriver&, const std::string&)>> raw_command_members() {
    return {[](alpacacore::TelescopeDriver& d, const std::string& c) { (void)d.command_blind(c, true); },
            [](alpacacore::TelescopeDriver& d, const std::string& c) { (void)d.command_blind(c, false); },
            [](alpacacore::TelescopeDriver& d, const std::string& c) { (void)d.command_bool(c, true); },
            [](alpacacore::TelescopeDriver& d, const std::string& c) { (void)d.command_bool(c, false); },
            [](alpacacore::TelescopeDriver& d, const std::string& c) { (void)d.command_string(c, true); },
            [](alpacacore::TelescopeDriver& d, const std::string& c) { (void)d.command_string(c, false); }};
}
}  // namespace

TEST_CASE("Celestron Command* - motion site and time commands and a concatenated read are refused unsent",
          "[celestron][telescope][goto-safety]") {
    auto st = make_handset();
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::celestron::create_celestron_telescope(0, endpoint(server.port()));
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    const int gotos = st->goto_requests.load();
    const int site_writes = st->command_count('W');
    const int time_writes = st->command_count('H');

    for (const auto& member : raw_command_members()) {
        for (const std::string& command : {kRawGoto, kRawMove, kRawSetSite, kRawSetTime, std::string("VR1234,5678")}) {
            require_alpaca_error([&] { member(*driver, command); }, alpacacore::AlpacaError::InvalidOperation);
        }
    }
    CHECK(st->goto_requests.load() == gotos);
    CHECK(exact_command_count(*st, kRawMove) == 0);
    CHECK(st->command_count('W') == site_writes);
    CHECK(st->command_count('H') == time_writes);
    driver->set_connected(false);
}

TEST_CASE("Celestron Command* - a position read on the allow-list is still answered",
          "[celestron][telescope][goto-safety]") {
    auto st = make_handset();
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::celestron::create_celestron_telescope(0, endpoint(server.port()));
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    CHECK(driver->command_string("e", true) == "12AB0500,20000500");
    CHECK(driver->command_string("e", false) == "12AB0500,20000500");
    driver->set_connected(false);
}

TEST_CASE("Celestron Command* - with Allow raw motion commands on a GOTO and a move reach the mount",
          "[celestron][telescope][goto-safety]") {
    auto st = make_handset();
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::celestron::create_celestron_telescope(0, endpoint(server.port()));
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    const int gotos = st->goto_requests.load();
    driver->set_allow_raw_motion_commands(true);
    CHECK_NOTHROW(driver->command_blind(kRawGoto, true));
    CHECK(st->goto_requests.load() == gotos + 1);
    CHECK_NOTHROW(driver->command_bool(kRawMove, false));
    CHECK(exact_command_count(*st, kRawMove) == 1);
    CHECK_NOTHROW(driver->command_blind("M", false));  // cancel the fake's GOTO
    driver->set_allow_raw_motion_commands(false);
    require_alpaca_error([&] { (void)driver->command_blind(kRawGoto, true); },
                         alpacacore::AlpacaError::InvalidOperation);
    CHECK(st->goto_requests.load() == gotos + 1);
    driver->set_connected(false);
}

// #2767: on this pier-W GEM a target one hour east of the meridian (HA = -1 h) needs the forced meridian flip, which
// drives both motors with MC_GOTO_FAST past the handset's own GOTO and its limits. Until a rig run validates that path,
// each GoTo that needs it is refused before anything is sent; a target that needs no flip still slews through the HC.
namespace {

int mc_goto_fast_count(FakeCelestronHandset& st) {
    std::lock_guard<std::mutex> lock(st.command_mutex);
    return static_cast<int>(std::count_if(st.commands.begin(), st.commands.end(), [](const std::string& command) {
        return command.size() >= 4 && command[0] == 'P' && static_cast<unsigned char>(command[3]) == 0x02;
    }));
}

}  // namespace

TEST_CASE("Celestron NexStar - a GoTo that needs the forced meridian flip is refused and sends no motor GOTO",
          "[celestron][telescope][async][goto-safety]") {
    // A refusal a client can trigger is not logged at WARNING or above (decision 0007 rule 9).
    std::atomic<int> flip_warnings{0};
    struct SinkGuard {
        alpacacore::logging::LogSink previous = alpacacore::logging::get_log_sink();
        ~SinkGuard() { alpacacore::logging::set_log_sink(previous); }
    } sink_guard;
    alpacacore::logging::set_log_sink(
        [&](alpacacore::logging::LogLevel level, std::string_view component, std::string_view message) {
            if (level >= alpacacore::logging::LogLevel::Warn && component == "Celestron" &&
                message.find("meridian flip") != std::string_view::npos) {
                ++flip_warnings;
            }
        });
    auto st = make_handset();
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::celestron::create_celestron_telescope(0, endpoint(server.port()));
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    const double ra_before = driver->get_right_ascension();
    const double dec_before = driver->get_declination();
    const double flip_ra = std::fmod(no_flip_ra_hours() + 2.0, 24.0);
    driver->set_target_right_ascension(flip_ra);
    driver->set_target_declination(20.0);

    const std::vector<std::pair<const char*, std::function<void()>>> gotos = {
        {"SlewToCoordinates", [&] { driver->slew_to_coordinates(flip_ra, 20.0); }},
        {"SlewToCoordinatesAsync", [&] { driver->slew_to_coordinates_async(flip_ra, 20.0); }},
        {"SlewToTarget", [&] { driver->slew_to_target(); }},
        {"SlewToTargetAsync", [&] { driver->slew_to_target_async(); }},
    };
    for (const auto& [member, call] : gotos) {
        INFO(member);
        std::string message;
        CHECK(alpacacore::test::error_code_of(call, &message) == alpacacore::AlpacaError::InvalidOperation);
        CHECK(message.find("forced meridian flip") != std::string::npos);
        CHECK(message.find("disabled pending validation") != std::string::npos);
        CHECK_FALSE(driver->get_slewing());
    }
    // Nothing moved: no motor GOTO, no HC GOTO, and the mount reports where it was.
    CHECK_FALSE(wait_until([&] { return st->goto_count.load() != 0; }, 300ms));
    CHECK(mc_goto_fast_count(*st) == 0);
    CHECK(st->goto_requests.load() == 0);
    CHECK(driver->get_right_ascension() == ra_before);
    CHECK(driver->get_declination() == dec_before);
    CHECK(flip_warnings.load() == 0);

    // A target that needs no flip slews as before: one HC GOTO, still no motor GOTO.
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(no_flip_ra_hours(), 20.0));
    CHECK(wait_until([&] { return st->goto_count.load() == 1; }, 3s));
    CHECK(st->goto_requests.load() == 1);
    CHECK(mc_goto_fast_count(*st) == 0);
    driver->set_connected(false);
}

TEST_CASE("Celestron NexStar CGX and CGX-L use the handset GoTo and verify its landing pier side",
          "[celestron][telescope][goto-safety][nexstar-handset-flip]") {
    const bool asynchronous = GENERATE(false, true);
    const char reported_pier = GENERATE('E', 'W', '?');
    const unsigned char model_id = GENERATE(23, 24);
    alpacacore::test::FakeTaskClock clock;
    auto handset = make_handset(clock);
    handset->model_id.store(model_id);
    const auto respond = handset->responder();
    alpacacore::test::FakeMountServer server([&](const std::string& command) {
        if (command == "w") return std::string("\x28\0\0\0\0\0\0\0#", 9);
        if (command == "p" && handset->goto_count.load() > 0) return std::string{reported_pier, '#'};
        return respond(command);
    });
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::celestron::create_celestron_telescope_with_site(
        0, endpoint(server.port()), 40.0, 0.0, std::nullopt, false,
        alpacacore::vendor::celestron::CelestronAlignmentSetting::Auto, clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, 10s));
    const double ra = std::fmod(no_flip_ra_hours() + 4.0, 24.0);  // HA -3 h
    REQUIRE(driver->get_destination_side_of_pier(ra, 85.0) == 1);
    // Below the horizon: a valid target past a limit is InvalidOperation, on every slew member. Nothing is sent.
    namespace AlpacaError = alpacacore::AlpacaError;
    using alpacacore::test::error_code_of;
    CHECK(error_code_of([&] { driver->slew_to_coordinates_async(ra, -85.0); }) == AlpacaError::InvalidOperation);
    CHECK(error_code_of([&] { driver->slew_to_coordinates(ra, -85.0); }) == AlpacaError::InvalidOperation);
    driver->set_target_right_ascension(ra);
    driver->set_target_declination(-85.0);
    CHECK(error_code_of([&] { driver->slew_to_target_async(); }) == AlpacaError::InvalidOperation);
    CHECK(error_code_of([&] { driver->slew_to_target(); }) == AlpacaError::InvalidOperation);
    CHECK(error_code_of([&] { driver->slew_to_coordinates_async(ra, -90.1); }) == AlpacaError::InvalidValue);
    CHECK(handset->goto_requests.load() == 0);

    std::string failure;
    if (asynchronous) {
        REQUIRE_NOTHROW(driver->slew_to_coordinates_async(ra, 85.0));
        REQUIRE(wait_until([&] { return handset->goto_count.load() == 1; }, 3s));
        REQUIRE(advance_until(clock, [&] { return read_slewing(*driver, &failure) != SlewingRead::True; }));
    } else {
        run_virtual(
            clock, [&] { alpacacore::test::error_code_of([&] { driver->slew_to_coordinates(ra, 85.0); }, &failure); },
            [&] { return handset->goto_count.load() == 1; });
    }
    CHECK(handset->goto_requests.load() == 1);
    CHECK(mc_goto_fast_count(*handset) == 0);
    if (reported_pier != '?') {
        CHECK(failure.empty());
        CHECK(driver->get_side_of_pier() == (reported_pier == 'E' ? 1 : 0));
        CHECK_FALSE(driver->get_slewing());
    } else {
        CHECK(failure.find("without a verified landing pier side") != std::string::npos);
        CHECK(read_slewing(*driver) == SlewingRead::Threw);
    }
    driver->set_connected(false);
    CHECK(error_code_of([&] { driver->slew_to_coordinates_async(ra, -85.0); }) == AlpacaError::NotConnected);
}

TEST_CASE("Celestron NexStar CGX and CGX-L refuse cross-pier GoTos at southern and equatorial sites",
          "[celestron][telescope][goto-safety][nexstar-handset-flip]") {
    const unsigned char model_id = GENERATE(23, 24);
    const double latitude = GENERATE(-30.0, 0.0);
    CAPTURE(model_id, latitude);
    alpacacore::test::FakeTaskClock clock;
    auto handset = make_handset(clock);
    handset->model_id.store(model_id);
    alpacacore::test::FakeMountServer server(handset->responder());
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, 10s));
    alpacacore::vendor::celestron::set_status_poll_paused_for_testing(*driver, true);
    driver->set_site_latitude(latitude);
    REQUIRE(driver->get_site_latitude() == latitude);

    const double ra = std::fmod(no_flip_ra_hours() + 4.0, 24.0);  // HA -3 h
    constexpr double dec = -20.0;                                 // Above the horizon at both sites.
    REQUIRE(driver->get_destination_side_of_pier(ra, dec) == 1);
    alpacacore::test::require_alpaca_error([&] { driver->slew_to_coordinates_async(ra, dec); },
                                           alpacacore::AlpacaError::InvalidOperation);
    CHECK_FALSE(driver->get_slewing());
    CHECK(handset->goto_requests.load() == 0);
    CHECK(mc_goto_fast_count(*handset) == 0);
    driver->set_connected(false);
}

TEST_CASE("Celestron NexStar refuses a cross-pier GoTo on an Advanced VX",
          "[celestron][telescope][goto-safety][nexstar-handset-flip]") {
    alpacacore::test::FakeTaskClock clock;
    auto handset = make_handset(clock);
    handset->model_id.store(20);  // Advanced VX
    alpacacore::test::FakeMountServer server(handset->responder());
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, 10s));
    alpacacore::vendor::celestron::set_status_poll_paused_for_testing(*driver, true);
    REQUIRE(driver->get_name() == "Celestron Advanced VX");
    driver->set_site_latitude(40.0);
    REQUIRE(driver->get_site_latitude() == 40.0);
    const double ra = std::fmod(no_flip_ra_hours() + 4.0, 24.0);
    REQUIRE(driver->get_side_of_pier() == 0);
    REQUIRE(driver->get_destination_side_of_pier(ra, 20.0) == 1);
    alpacacore::test::require_alpaca_error([&] { driver->slew_to_coordinates_async(ra, 20.0); },
                                           alpacacore::AlpacaError::InvalidOperation);
    CHECK_FALSE(driver->get_slewing());
    CHECK(handset->goto_requests.load() == 0);
    CHECK(mc_goto_fast_count(*handset) == 0);
    driver->set_connected(false);
}

TEST_CASE("Celestron NexStar starts CGX and CGX-L with their measured RA slew leads",
          "[celestron][telescope][async][ra-offset]") {
    alpacacore::test::FakeTaskClock clock;
    auto handset = make_handset(clock);
    const auto [model, expected_lead] =
        GENERATE(std::make_pair(23, 25.0), std::make_pair(24, 27.0),
                 std::make_pair(static_cast<int>(FakeCelestronHandset::kCpcModel), 0.0));
    handset->model_id.store(static_cast<unsigned char>(model));
    handset->pier_side.store('0');

    alpacacore::test::FakeMountServer server(handset->responder());
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, 10s));

    constexpr double ra_hours = 6.0;
    driver->slew_to_coordinates_async(ra_hours, 20.0);
    REQUIRE(wait_until([&] { return handset->goto_count.load() == 1; }, 3s));
    double wire_ra_deg = 0.0;
    double wire_dec_deg = 0.0;
    REQUIRE(alpacacore::test::hc_wire::parse_aim(handset->goto_text(), wire_ra_deg, wire_dec_deg));
    const double lead_arcseconds = (wire_ra_deg - ra_hours * 15.0) * 3600.0;
    CHECK(lead_arcseconds == Catch::Approx(expected_lead).margin(0.1));
    driver->set_connected(false);
}

TEST_CASE("Celestron NexStar - reconnect keeps the learned RA lead only for the same model",
          "[celestron][telescope][async][ra-offset]") {
    const bool same_model = GENERATE(false, true);
    alpacacore::test::FakeTaskClock clock;
    auto handset = make_handset(clock);
    handset->pier_side.store('0');
    alpacacore::test::FakeMountServer server(handset->responder());
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, 10s));

    constexpr double ra_hours = 6.0;
    run_virtual(
        clock, [&] { driver->slew_to_coordinates(ra_hours, 20.0); }, [&] { return handset->goto_count.load() == 1; });
    driver->set_connected(false);

    if (!same_model) {
        handset->model_id.store(FakeCelestronHandset::kCpcModel);
    }
    REQUIRE(alpacacore::test::settle_connected(*driver, true, 10s));
    driver->slew_to_coordinates_async(ra_hours, 20.0);
    REQUIRE(wait_until([&] { return handset->goto_count.load() == 2; }, 3s));

    double wire_ra_deg = 0.0;
    double wire_dec_deg = 0.0;
    REQUIRE(alpacacore::test::hc_wire::parse_aim(handset->goto_text(), wire_ra_deg, wire_dec_deg));
    const double lead_arcseconds = (wire_ra_deg - ra_hours * 15.0) * 3600.0;
    CHECK(lead_arcseconds == Catch::Approx(same_model ? 13.5 : 0.0).margin(0.1));
    driver->set_connected(false);
}

// ---- Target, guide-rate, Park and Sync members on their own (#2881) ----

TEST_CASE("Celestron NexStar - SlewToTargetAsync, SlewToTarget and SyncToTarget run on the set target",
          "[celestron][telescope][async][target]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    driver->set_target_right_ascension(no_flip_ra_hours());
    driver->set_target_declination(20.0);

    driver->slew_to_target_async();
    CHECK(wait_until([&] { return st->goto_count.load() == 1; }, 3s));
    REQUIRE(advance_until(clock, [&] { return !driver->get_slewing(); }));
    run_virtual(clock, [&] { driver->slew_to_target(); }, [&] { return st->goto_count.load() >= 2; });
    CHECK(st->goto_count.load() == 2);

    driver->sync_to_target();  // the mount landed on the target, so the Sync is inside its bound
    CHECK(st->command_count('s') == 1);
    driver->set_connected(false);
}

TEST_CASE("Celestron NexStar - the RA and Dec guide-rate setters write the rate", "[celestron][telescope][guide]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    driver->set_guide_rate_right_ascension(0.003);
    driver->set_guide_rate_declination(0.002);
    CHECK(driver->get_guide_rate().ra == 0.003);
    CHECK(driver->get_guide_rate().dec == 0.002);
    driver->set_connected(false);
}

TEST_CASE("Celestron NexStar - a guide rate below half a percent of sidereal still guides at one percent",
          "[celestron][telescope][guide]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    alpacacore::GuideRate rate;
    rate.ra = 1e-5;  // 0.24% of sidereal rounds to 0
    rate.dec = 1e-5;
    driver->set_guide_rate(rate);
    driver->pulse_guide(2, 100);  // East: negative on the RA motor
    REQUIRE(st->guide_command_count(0) == 1);
    std::string guide;
    {
        std::lock_guard<std::mutex> lock(st->command_mutex);
        for (const auto& command : st->commands) {
            if (command.size() >= 8 && command[0] == 'P' && static_cast<unsigned char>(command[3]) == 0x26) {
                guide = command;
            }
        }
    }
    CHECK(static_cast<signed char>(guide[4]) == -1);
    REQUIRE(advance_until(clock, [&] { return !driver->get_is_pulse_guiding(); }));
    driver->set_connected(false);
}

TEST_CASE("Celestron NexStar - Park on a parked mount sends nothing", "[celestron][telescope][async][park]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    select_current_park_side(*driver, *st);
    driver->park();
    REQUIRE(advance_until(clock, [&] { return driver->get_at_park() && !driver->get_slewing(); }));
    const int gotos = st->goto_requests.load();
    const int requests = st->requests.load();
    driver->park();
    CHECK(driver->get_at_park());
    CHECK(st->goto_requests.load() == gotos);
    CHECK(st->requests.load() == requests);
    driver->set_connected(false);
}

TEST_CASE("Celestron NexStar - a Sync to the last count before 24 h sends RA zero", "[celestron][telescope][sync]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    st->set_position("FFFFFF00,20000000#");  // RA one count short of 24 h, Dec 45
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    driver->sync_to_coordinates(23.9999999, 45.0);  // rounds to 2^24 counts: one full turn, which is count 0
    std::string sync;
    {
        std::lock_guard<std::mutex> lock(st->command_mutex);
        for (const auto& command : st->commands) {
            if (!command.empty() && (command[0] == 's' || command[0] == 'S')) sync = command;
        }
    }
    CHECK(sync.rfind("s00000000,", 0) == 0);
    driver->set_connected(false);
}

TEST_CASE("Celestron NexStar - the deferred factory refuses an empty connection resolver",
          "[celestron][telescope][unit]") {
    alpacacore::test::require_alpaca_error(
        [] { (void)alpacacore::vendor::celestron::create_celestron_telescope_deferred(0, {}); },
        alpacacore::AlpacaError::InvalidValue);
}

TEST_CASE("Celestron NexStar CGX and CGX-L refuse cross-pier Park before starting its worker",
          "[celestron][telescope][park][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    const int expected_side = GENERATE(0, 1);
    const unsigned char model_id = GENERATE(23, 24);
    CAPTURE(model_id);
    auto st = make_handset(clock);
    st->model_id.store(model_id);
    // Put the saved target on each side of the meridian independently of the wall time.
    const double target_ra = std::fmod(no_flip_ra_hours() + (expected_side == 0 ? 0.0 : 12.0), 24.0);
    st->set_position(alpacacore::test::hc_wire::axis_pair(target_ra * 15.0, 85.0, true));
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, 10s));
    alpacacore::vendor::celestron::set_status_poll_paused_for_testing(*driver, true);
    // Use a northern site where a cross-pier coordinate GoTo is normally eligible.
    driver->set_site_latitude(40.0);
    REQUIRE(driver->get_site_latitude() == 40.0);
    driver->set_park();
    const double ra = driver->get_right_ascension();
    const double dec = driver->get_declination();
    const int side = driver->get_destination_side_of_pier(ra, dec);
    REQUIRE(side == expected_side);
    st->pier_side = side == 0 ? 'E' : 'W';
    const bool axis_was_moving = GENERATE(false, true);
    if (axis_was_moving) REQUIRE_NOTHROW(driver->move_axis(0, 1.0));
    std::atomic<int> workers{0};
    alpacacore::vendor::celestron::nexstar_seams_for_testing(*driver).slew_spawn.set([&](std::function<void()> body) {
        ++workers;
        return std::thread(std::move(body));
    });
    std::string reason;
    CHECK(alpacacore::test::error_code_of([&] { driver->park(); }, &reason) ==
          alpacacore::AlpacaError::InvalidOperation);
    CHECK(reason.find("forced meridian flip") != std::string::npos);
    CHECK(workers.load() == 0);
    CHECK_FALSE(driver->get_at_park());
    CHECK(driver->get_slewing() == axis_was_moving);
    CHECK(driver->get_right_ascension() == ra);
    CHECK(driver->get_declination() == dec);
    CHECK(mc_goto_fast_count(*st) == 0);
    CHECK(st->goto_requests.load() == 0);
    if (axis_was_moving) REQUIRE_NOTHROW(driver->move_axis(0, 0.0));
    driver->set_connected(false);
}

TEST_CASE("Celestron NexStar - Park refuses a pier side change between acceptance and its GOTO",
          "[celestron][telescope][park][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    const unsigned char model_id = GENERATE(23, 24);
    CAPTURE(model_id);
    auto st = make_handset(clock);
    st->model_id.store(model_id);
    st->set_position(alpacacore::test::hc_wire::axis_pair(no_flip_ra_hours() * 15.0, 85.0, true));
    std::atomic<bool> done{false};
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, 10s));
    alpacacore::vendor::celestron::set_status_poll_paused_for_testing(*driver, true);
    // Use a northern site where a cross-pier coordinate GoTo is normally eligible.
    driver->set_site_latitude(40.0);
    REQUIRE(driver->get_site_latitude() == 40.0);
    driver->set_park();
    const double ra = driver->get_right_ascension();
    const double dec = driver->get_declination();
    const int side = driver->get_destination_side_of_pier(ra, dec);
    REQUIRE((side == 0 || side == 1));
    st->pier_side = side == 0 ? 'W' : 'E';
    alpacacore::vendor::celestron::nexstar_seams_for_testing(*driver).slew_spawn.set([&](std::function<void()> body) {
        return std::thread([&, body = std::move(body)] {
            st->pier_side = side == 0 ? 'E' : 'W';
            body();
            done = true;
        });
    });
    REQUIRE_NOTHROW(driver->park());
    REQUIRE(wait_until([&] { return done.load() || st->goto_requests.load() > 0; }, 5s));
    CHECK(done.load());
    std::string reason;
    CHECK(read_slewing(*driver, &reason) == SlewingRead::Threw);
    CHECK(reason.find("forced meridian flip") != std::string::npos);
    CHECK(mc_goto_fast_count(*st) == 0);
    CHECK(st->goto_requests.load() == 0);
    driver->set_connected(false);
}

TEST_CASE("Celestron MoveAxis - the capped axis uses its own position while the other axis still jogs",
          "[celestron][telescope][async][goto-safety]") {
    enum class PositionSource : std::uint8_t { UnknownModel, AltAz, Motor };
    const auto source = GENERATE(PositionSource::UnknownModel, PositionSource::AltAz, PositionSource::Motor);
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    st->model_id = source == PositionSource::AltAz ? 7 : 0xff;
    if (source == PositionSource::Motor) {
        st->firmware_major = 0;
        st->firmware_minor = 0;
    }
    std::atomic<int> equatorial{0}, horizontal{0}, encoders{0}, statuses{0};
    const auto answer = st->responder();
    alpacacore::test::FakeMountServer server([&](const std::string& command) {
        if (command == "e" || command == "E") ++equatorial;
        if (command == "z" || command == "Z") ++horizontal;
        if (command == "L") ++statuses;
        if (command.size() == 8 && command[0] == 'P') {
            if (command[3] == 0x01) ++encoders;
            if (command[3] == 0x13) ++statuses;
        }
        return answer(command);
    });
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, 10s));
    alpacacore::vendor::celestron::set_status_poll_paused_for_testing(*driver, true);
    start_cap(clock, [&] { driver->move_axis(0, 1.0); });
    step_virtual(clock, 30s);
    start_cap(clock, [&] { driver->move_axis(1, 1.0); });
    const int second_axis_stops = axis_stop_count(*st, 1);
    equatorial.store(0);
    horizontal.store(0);
    encoders.store(0);
    statuses.store(0);
    step_virtual(clock, 28s);
    step_virtual_fine(clock, 6s);
    std::string reason;
    REQUIRE(read_slewing(*driver, &reason) == SlewingRead::Threw);
    CHECK(reason.find("MoveAxis on axis 0 ran 60 s") != std::string::npos);
    CHECK(axis_stop_count(*st, 1) == second_axis_stops);
    CHECK(statuses.load() == 0);
    CHECK((equatorial.load() > 0) == (source == PositionSource::UnknownModel));
    CHECK((horizontal.load() > 0) == (source == PositionSource::AltAz));
    CHECK((encoders.load() > 0) == (source == PositionSource::Motor));
    driver->move_axis(1, 0.0);
    driver->set_connected(false);
}

// #4396: the mount answers the stops of a MoveAxis time limit and turns on. RA alone turns in this fake (`unsettled`).
namespace {

struct IgnoredLimitRig {
    alpacacore::test::FakeTaskClock clock;
    std::shared_ptr<FakeCelestronHandset> st = make_handset(clock);
    std::atomic<bool> lose_rates{false};  // a rate other than 0 gets no answer
    std::atomic<bool> lose_aborts{false};
    std::atomic<bool> refuse_goto{false};
    alpacacore::test::FakeMountServer server{
        [this, answer = st->responder()](const std::string& command) -> std::string {
            const bool rate = command.size() > 5 && command[0] == 'P' && (command[3] == 6 || command[3] == 7);
            if (lose_rates && rate && (command[4] != 0 || command[5] != 0)) return {};
            if (lose_aborts && command == "M") return {};
            if (refuse_goto && !command.empty() && (command[0] == 'R' || command[0] == 'r')) return "1#";
            return answer(command);
        }};
    std::unique_ptr<alpacacore::TelescopeDriver> driver = make_driver(server.port(), clock, 300);

    IgnoredLimitRig() {
        REQUIRE(server.ok());
        REQUIRE(alpacacore::test::settle_connected(*driver, true, 10s));
        driver->set_move_axis_time_limit(5s);
    }
    void run_into_limit() {
        start_cap(clock, [&] { REQUIRE_NOTHROW(driver->move_axis(0, 1.0)); });
        st->unsettled.store(true);
        REQUIRE(wait_for_slewing_error("the stop failed: "));
    }
    bool wait_for_slewing_error(const std::string& text) {
        const auto raised = [&] {
            std::string reason;
            return read_slewing(*driver, &reason) == SlewingRead::Threw && reason.find(text) != std::string::npos;
        };
        return advance_until(clock, raised) &&
               clock.wait_for_woken_settled(10s);  // and the body that stored it has ended
    }
    // The stops ('M') that a Connect sends, once the mount obeys again.
    int stops_of_next_connect() {
        st->unsettled.store(false);
        const int stops = st->cancel_goto_count.load();
        REQUIRE(alpacacore::test::settle_connected(*driver, true, 10s));
        return st->cancel_goto_count.load() - stops;
    }
};

}  // namespace

TEST_CASE("Celestron MoveAxis - the next Connect sends the stop of a time limit that the mount ignored (#4396)",
          "[celestron][telescope][async][goto-safety][motion-limits]") {
    enum class Then : std::uint8_t {
        DuringCheck,
        AtRestSince,
        LostRenewal,
        OtherAxisStopped,
        LostAbort,
        // The rest end the MoveAxis. Until then a lost link owes its stop anyway (#2409).
        StopAgain,
        RefusedCap,
        Goto,
        Park,
        Home,
        RefusedGoto,
        RefusedStart
    };
    const auto then = GENERATE(Then::DuringCheck, Then::AtRestSince, Then::LostRenewal, Then::OtherAxisStopped,
                               Then::LostAbort, Then::StopAgain, Then::RefusedCap, Then::Goto, Then::Park, Then::Home,
                               Then::RefusedGoto, Then::RefusedStart);
    const bool link_lost = then >= Then::StopAgain && GENERATE(false, true);
    CAPTURE(then, link_lost);
    alpacacore::test::Latch held_body;  // outlives the driver, which joins the thread that waits on it
    IgnoredLimitRig rig;
    auto& driver = *rig.driver;
    if (then == Then::Park) select_current_park_side(driver, *rig.st);
    if (then == Then::DuringCheck) {
        start_cap(rig.clock, [&] { REQUIRE_NOTHROW(driver.move_axis(0, 1.0)); });
        const int stops = axis_stop_count(*rig.st, 0);
        rig.st->unsettled.store(true);
        REQUIRE(advance_until(rig.clock, [&] { return axis_stop_count(*rig.st, 0) > stops; }));
    } else {
        rig.run_into_limit();
    }
    if (then == Then::AtRestSince) {  // Slewing raises the failure all that time, and no poll ends what is owed
        rig.st->unsettled.store(false);
        step_virtual_fine(rig.clock, 12s);
        CHECK(read_slewing(driver) == SlewingRead::Threw);
    }
    if (then == Then::StopAgain) REQUIRE_NOTHROW(driver.move_axis(0, 0.0));
    if (then == Then::LostRenewal || then == Then::RefusedCap) {
        if (then == Then::RefusedCap) {
            alpacacore::vendor::celestron::nexstar_seams_for_testing(driver).move_axis_cap_spawn.set(
                [](const std::function<void()>&) -> std::thread {
                    throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
                });
        }
        rig.lose_rates = true;
        CHECK(alpacacore::test::error_code_of([&] { driver.move_axis(0, 0.5); }) != 0);
        rig.lose_rates = false;
    }
    if (then == Then::OtherAxisStopped) {  // by its own time limit, and that stop is verified
        start_cap(rig.clock, [&] { REQUIRE_NOTHROW(driver.move_axis(1, 1.0)); });
        REQUIRE(rig.wait_for_slewing_error("MoveAxis on axis 1 ran 5 s, the longest allowed; the driver stopped it"));
    }
    if (then == Then::LostAbort) {  // the stop of one axis does not end what the lost stop of both owes
        driver.set_move_axis_time_limit(300s);
        REQUIRE_NOTHROW(driver.move_axis(1, 1.0));
        rig.lose_aborts = true;
        CHECK(alpacacore::test::error_code_of([&] { driver.abort_slew(); }) != 0);
        REQUIRE(rig.wait_for_slewing_error("after 3 stops"));
        rig.lose_aborts = false;
        REQUIRE_NOTHROW(driver.move_axis(0, 0.0));
        const int stops = rig.st->cancel_goto_count.load();
        REQUIRE_NOTHROW(driver.move_axis(1, 0.0));
        CHECK(rig.st->cancel_goto_count.load() == stops + 1);  // so this one stops both again
    }
    if (then == Then::Goto || then == Then::Park) {
        rig.st->reject_goto.store(true);
        REQUIRE_NOTHROW(then == Then::Park ? driver.park()
                                           : driver.slew_to_coordinates_async(no_flip_ra_hours(), 20.0));
        REQUIRE(wait_until([&] { return read_slewing(driver) == SlewingRead::Threw; }, 10s));
        // Raised before the stops of the failure are out: the ones before the GOTO and these end with two Dec frames.
        REQUIRE(wait_until([&] { return axis_stop_count(*rig.st, 1) == 4; }, 10s));
        rig.st->reject_goto.store(false);
    }
    if (then == Then::Home) {
        rig.st->reject_level_start.store(true);
        CHECK(alpacacore::test::error_code_of([&] { driver.find_home(); }) != 0);
        rig.st->reject_level_start.store(false);
    }
    if (then == Then::RefusedGoto) {  // only the stop in front of it went out for the MoveAxis
        rig.refuse_goto = true;
        REQUIRE_NOTHROW(driver.slew_to_coordinates_async(no_flip_ra_hours(), 20.0));
        REQUIRE(wait_until([&] { return read_slewing(driver) == SlewingRead::Threw; }, 10s));
        rig.refuse_goto = false;
    }
    if (then == Then::RefusedStart) {  // a Park with no thread, over a slew that has sent nothing: both end with a stop
        const alpacacore::test::ReleaseLatchOnExit release_body{held_body};
        auto& spawn = alpacacore::vendor::celestron::nexstar_seams_for_testing(driver).slew_spawn;
        spawn.set(alpacacore::test::spawn_held_by(held_body));
        REQUIRE_NOTHROW(driver.slew_to_coordinates_async(no_flip_ra_hours(), 20.0));
        REQUIRE(held_body.wait_entered());
        spawn.set([](const std::function<void()>&) -> std::thread {
            throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
        });
        CHECK(alpacacore::test::error_code_of([&] { driver.park(); }) != 0);
        spawn.set({});
        held_body.release();
        REQUIRE(rig.st->goto_count.load() == 0);
    }
    if (link_lost) {
        const bool silent = then == Then::StopAgain;
        rig.st->silent.store(silent);
        if (!silent) rig.server.reset_connections();
        REQUIRE(advance_until(rig.clock, [&] { return !driver.get_connected(); }, silent ? 5s : 1s));
        rig.st->silent.store(false);
    } else {
        driver.set_connected(false);
    }
    CHECK(rig.stops_of_next_connect() == 1);
    CHECK(driver.get_slewing());  // until the check has verified the stop
    CHECK(advance_until(rig.clock, [&] { return read_slewing(driver) == SlewingRead::False; }));
    driver.set_connected(false);
    CHECK(rig.stops_of_next_connect() == 0);
    driver.set_connected(false);
}

// #4396: a stop owed to a mount at rest, or to a motion that is over, would end what another client started since.
TEST_CASE("Celestron MoveAxis - the next Connect owes no stop once a time limit's stop is done with (#4396)",
          "[celestron][telescope][async][goto-safety][motion-limits]") {
    enum class Then : std::uint8_t { Verified, StopObeyed, Renewed, Goto };
    const auto then = GENERATE(Then::Verified, Then::StopObeyed, Then::Renewed, Then::Goto);
    CAPTURE(then);
    IgnoredLimitRig rig;
    auto& driver = *rig.driver;
    if (then == Then::Verified) {
        start_cap(rig.clock, [&] { REQUIRE_NOTHROW(driver.move_axis(0, 1.0)); });
        REQUIRE(rig.wait_for_slewing_error("the driver stopped it"));
    } else {
        rig.run_into_limit();
        rig.st->unsettled.store(false);
    }
    if (then == Then::StopObeyed) {
        REQUIRE_NOTHROW(driver.move_axis(0, 0.0));
        step_virtual_fine(rig.clock, 12s);  // the polls see the mount at rest
    }
    if (then == Then::Renewed) {
        REQUIRE_NOTHROW(driver.move_axis(0, 0.5));
        REQUIRE_NOTHROW(driver.move_axis(0, 0.0));
    }
    if (then == Then::Goto) {
        rig.st->goto_never_ends.store(true);
        REQUIRE_NOTHROW(driver.slew_to_coordinates_async(no_flip_ra_hours(), 20.0));
        REQUIRE(wait_until([&] { return rig.st->goto_count.load() == 1; }, 10s));
    }
    driver.set_connected(false);
    CHECK(rig.stops_of_next_connect() == 0);
    driver.set_connected(false);
}

// #4396: a GOTO with no answer owes the stop of the MoveAxis that it replaced only when that one's time limit was
// ignored.
TEST_CASE(
    "Celestron MoveAxis - a lost GOTO over a MoveAxis inside its time limit owes the next Connect no stop (#4396)",
    "[celestron][telescope][async][goto-safety][motion-limits]") {
    IgnoredLimitRig rig;
    auto& driver = *rig.driver;
    driver.set_move_axis_time_limit(300s);
    start_cap(rig.clock, [&] { REQUIRE_NOTHROW(driver.move_axis(0, 1.0)); });
    rig.st->reject_goto.store(true);
    REQUIRE_NOTHROW(driver.slew_to_coordinates_async(no_flip_ra_hours(), 20.0));
    REQUIRE(wait_until([&] { return read_slewing(driver) == SlewingRead::Threw; }, 10s));
    REQUIRE(wait_until([&] { return axis_stop_count(*rig.st, 1) == 4; }, 10s));
    rig.st->reject_goto.store(false);
    driver.set_connected(false);
    CHECK(rig.stops_of_next_connect() == 0);
    driver.set_connected(false);
}
