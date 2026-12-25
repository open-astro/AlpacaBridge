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

// Operation-slot start refusals, SynScan (decision 0006, "Thread refusal"): an
// initiator that cancelled a goto body in flight and then has its slot start
// refused has to stop the mount itself and publish the AbortSlew state; a
// refusal that replaced nothing restores every flag the initiator set and
// sends no stop.

#include <alpacacore/telescope_driver.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/vendor/synscan/synscan_telescope_driver.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <exception>
#include <functional>
#include <future>
#include <memory>
#include <mutex>
#include <string>
#include <system_error>
#include <thread>
#include <utility>
#include <vector>

#include "catch2_compat.h"
#include "concurrency_stress.h"  // settle_connected
#include "driver_rig.h"
#include "fake_mount_server.h"
#include "fake_synscan_handset.h"
#include "fake_task_clock.h"
#include "send_fault_guard.h"

namespace {

using Clock = std::chrono::steady_clock;
using alpacacore::test::require_alpaca_error;

using alpacacore::test::FakeSynScanHandset;
using alpacacore::test::SynScanGotoLanding;
using alpacacore::test::wait_until;
using namespace std::chrono_literals;

// This file's handset: a GOTO is timed but never moves the mount, which stays at 12AB0500,20000500.
std::shared_ptr<FakeSynScanHandset> make_handset(
    alpacacore::util::TaskClock& clock = alpacacore::util::default_task_clock()) {
    return std::make_shared<FakeSynScanHandset>(clock, SynScanGotoLanding::Stays, "12AB0500,20000500#");
}

alpacacore::vendor::synscan::ConnectionInfo endpoint(int port) {
    alpacacore::vendor::synscan::ConnectionInfo info;
    info.type = alpacacore::vendor::synscan::ConnectionType::Network;
    info.host = "127.0.0.1";
    info.tcp_port = port;
    info.response_timeout_ms = 1000;
    return info;
}

void refuse_slot_threads(alpacacore::TelescopeDriver& driver) {
    alpacacore::vendor::synscan::seams_for_testing(driver).slew_spawn.set([](std::function<void()>) -> std::thread {
        throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
    });
}

struct Rig {
    alpacacore::test::FakeTaskClock clock;
    std::shared_ptr<FakeSynScanHandset> st = make_handset(clock);
    std::unique_ptr<alpacacore::test::FakeMountServer> server;
    std::unique_ptr<alpacacore::TelescopeDriver> driver;
    Rig() {
        server = std::make_unique<alpacacore::test::FakeMountServer>(st->responder());
        REQUIRE(server->ok());
        driver = alpacacore::vendor::synscan::create_synscan_telescope_with_site(
            0, endpoint(server->port()), alpacacore::vendor::synscan::SynScanVersion::V4, std::nullopt, std::nullopt,
            std::nullopt, std::nullopt, alpacacore::vendor::synscan::SynScanAlignmentSetting::Auto, clock);
        REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    }
    ~Rig() { driver->set_connected(false); }
};

// Starts a goto and lets it dispatch, then issues `second` while the slot's
// thread factory refuses (EAGAIN). The initiator has by then cancelled the
// goto body in flight, so nobody else will stop the mount.
void refused_slot_start_stops_mount(const std::function<void(alpacacore::TelescopeDriver&)>& second) {
    Rig rig;
    rig.driver->slew_to_coordinates_async(5.5, 20.0);
    REQUIRE(wait_until([&] { return rig.st->goto_count.load() == 1; }, 5s));
    REQUIRE(rig.driver->get_slewing());
    const int cancels_before = rig.st->command_count('M');

    refuse_slot_threads(*rig.driver);
    // The stop is verified on the task clock (#2412).
    alpacacore::test::require_alpaca_error(
        [&] { alpacacore::test::call_stepping(rig.clock, [&] { second(*rig.driver); }); },
        alpacacore::AlpacaError::DriverException);

    CHECK(rig.st->command_count('M') == cancels_before + 1);  // the GOTO was cancelled
    CHECK_FALSE(rig.driver->get_slewing());
    CHECK_FALSE(rig.driver->get_at_park());
}

// A refused start that replaced nothing must put back every field the
// initiator's locked block wrote, not only Slewing: a MoveAxis in motion stays
// reported as Slewing, and no stop is sent because the axis is still driven.
void refused_start_keeps_move_axis(const std::function<void(alpacacore::TelescopeDriver&)>& second) {
    Rig rig;
    rig.driver->move_axis(0, 0.5);
    REQUIRE(rig.driver->get_slewing());
    const int cancels_before = rig.st->command_count('M');
    const int passthrough_before = rig.st->command_count('P');

    refuse_slot_threads(*rig.driver);
    require_alpaca_error([&] { second(*rig.driver); }, alpacacore::AlpacaError::DriverException);

    CHECK(rig.st->command_count('M') == cancels_before);  // nothing in the slot: nothing to cancel
    CHECK(rig.st->command_count('P') == passthrough_before);
    CHECK(rig.driver->get_slewing());  // axis 0 is still driven
    // The jog keeps its 60 s limit, which stops it and reports it (#4014).
    std::string error;
    const auto reported = [&] {
        return alpacacore::test::error_code_of([&] { (void)rig.driver->get_slewing(); }, &error) != 0;
    };
    CHECK(alpacacore::test::step_until(rig.clock, reported, {.step = 500ms, .limit = 65s}));
    CHECK(rig.st->command_count('P') > passthrough_before);
    CHECK(error.find("the longest allowed; the driver stopped it") != std::string::npos);
}

using Command = std::function<void(alpacacore::TelescopeDriver&)>;
const Command kPark = [](alpacacore::TelescopeDriver& d) { d.park(); };
const Command kSlewAsync = [](alpacacore::TelescopeDriver& d) { d.slew_to_coordinates_async(5.5, 20.0); };
const Command kSlew = [](alpacacore::TelescopeDriver& d) { d.slew_to_coordinates(5.5, 20.0); };

// Jogs Dec under a cap of 2 s and returns the thread of the cap body once it waits on the task clock.
std::thread::id jog_dec_capped(Rig& rig) {
    std::promise<std::thread::id> started;
    auto& seam = alpacacore::vendor::synscan::seams_for_testing(*rig.driver).move_axis_cap_spawn;
    seam.set([&started](std::function<void()> body) {
        std::thread thread(std::move(body));
        started.set_value(thread.get_id());
        return thread;
    });
    rig.driver->set_move_axis_time_limit(2s);
    rig.driver->move_axis(1, 0.5);
    seam.set([](std::function<void()> body) { return std::thread(std::move(body)); });
    const auto cap = started.get_future().get();
    REQUIRE(rig.clock.wait_for_waiter_thread(cap, 5s));
    return cap;
}

bool is_dec_stop(const std::string& c) { return c.size() >= 6 && c[0] == 'P' && c[2] == 17 && c[4] == 0 && c[5] == 0; }

int dec_stops(Rig& rig) {
    const auto log = rig.st->command_snapshot();
    return static_cast<int>(std::count_if(log.begin(), log.end(), is_dec_stop));
}

void step_virtual(alpacacore::test::FakeTaskClock& clock, std::chrono::milliseconds span) {
    for (auto done = 0ms; done < span; done += 250ms) {
        clock.advance(250ms);
        clock.wait_for_woken_settled(2s);
    }
}

}  // namespace

TEST_CASE("SynScan slot - a refused goto start stops the mount when it replaced a goto",
          "[synscan][telescope][async][slot]") {
    refused_slot_start_stops_mount([](alpacacore::TelescopeDriver& d) { d.slew_to_coordinates_async(6.5, 25.0); });
}

TEST_CASE("SynScan slot - a refused park start stops the mount when it replaced a goto",
          "[synscan][telescope][async][slot]") {
    refused_slot_start_stops_mount([](alpacacore::TelescopeDriver& d) { d.park(); });
}

// #4015: a Dec pulse and a Park do not read the tracking mode, so in a new connection only the status poll has it.
TEST_CASE("SynScan slot - a refused park start over a pulse restores the tracking mode the status poll read (#4015)",
          "[synscan][telescope][async][slot]") {
    Rig rig;
    rig.driver->pulse_guide(0, 60000);
    REQUIRE(rig.driver->get_tracking());
    REQUIRE(rig.st->command_count('T') == 0);
    refuse_slot_threads(*rig.driver);
    require_alpaca_error([&] { alpacacore::test::call_stepping(rig.clock, [&] { rig.driver->park(); }); },
                         alpacacore::AlpacaError::DriverException);
    CHECK(rig.st->command_count('M') == 1);  // the stops went out, and they turn tracking off
    const auto sent = rig.st->command_snapshot();
    CHECK(std::count(sent.begin(), sent.end(), std::string("T\x01")) == 1);
    CHECK(rig.driver->get_tracking());
}

TEST_CASE("SynScan slot - disconnect during a refused start's verified stop preserves the start error",
          "[synscan][telescope][async][slot]") {
    const bool park = GENERATE(false, true);
    CAPTURE(park);
    Rig rig;
    rig.driver->slew_to_coordinates_async(5.5, 20.0);
    REQUIRE(wait_until([&] { return rig.st->goto_count.load() == 1; }, 5s));
    refuse_slot_threads(*rig.driver);
    std::atomic<bool> closing{false};
    alpacacore::vendor::synscan::seams_for_testing(*rig.driver).closing.set([&] { closing = true; });
    std::atomic<bool> refusal_done{false};
    std::exception_ptr failure;
    std::jthread refusal([&] {
        try {
            if (park) {
                rig.driver->park();
            } else {
                rig.driver->slew_to_coordinates_async(6.5, 25.0);
            }
        } catch (...) {
            failure = std::current_exception();
        }
        refusal_done = true;
    });
    const bool in_verifier = rig.clock.wait_for_waiter_thread(refusal.get_id(), 5s);
    const int cancels = rig.st->command_count('M');
    std::jthread disconnect([&] { rig.driver->set_connected(false); });
    const bool closing_during_stop = wait_until([&] { return closing.load(); }, 5s);
    const bool completed = rig.clock.drain_until([&] { return refusal_done.load(); }, 100ms, 5s);
    refusal.join();
    disconnect.join();
    alpacacore::vendor::synscan::seams_for_testing(*rig.driver).closing.set({});
    REQUIRE(in_verifier);
    CHECK(closing_during_stop);
    CHECK(completed);
    CHECK(cancels == 1);
    REQUIRE(failure);
    const auto message = alpacacore::test::alpaca_error_message([&] { std::rethrow_exception(failure); },
                                                                alpacacore::AlpacaError::DriverException);
    CHECK(message.find("start") != std::string::npos);
    CHECK_FALSE(rig.driver->get_connected());
}

// A stop that fails to send is not verified or resent: the mount may still be moving, and Slewing says so.
TEST_CASE("SynScan slot - a refused start whose stop fails to send keeps the failure for Slewing",
          "[synscan][telescope][async][slot][send-fault]") {
    using SendFault = alpacacore::test::SendFaultGuard<alpacacore::vendor::synscan::SynScanProtocolWrapper>;
    Rig rig;
    rig.driver->slew_to_coordinates_async(5.5, 20.0);
    REQUIRE(wait_until([&] { return rig.st->goto_count.load() == 1; }, 5s));
    refuse_slot_threads(*rig.driver);
    SendFault fault(EHOSTUNREACH, [](const std::string& c) { return !c.empty() && (c[0] == 'M' || c[0] == 'P'); });
    fault.arm();
    require_alpaca_error(
        [&] { alpacacore::test::call_stepping(rig.clock, [&] { rig.driver->slew_to_coordinates_async(6.5, 25.0); }); },
        alpacacore::AlpacaError::DriverException);
    CHECK(fault.failed() >= 1);
    std::string message;
    CHECK(alpacacore::test::error_code_of([&] { (void)rig.driver->get_slewing(); }, &message) ==
          alpacacore::AlpacaError::DriverException);
    CHECK(message.rfind("stop after refused slew start failed: ", 0) == 0);
    CHECK(message.find("the mount may still be moving") != std::string::npos);
    fault.disarm();
}

TEST_CASE("SynScan slot - a refused goto start on an idle mount cancels nothing", "[synscan][telescope][async][slot]") {
    Rig rig;
    const int cancels_before = rig.st->command_count('M');

    refuse_slot_threads(*rig.driver);
    require_alpaca_error([&] { rig.driver->slew_to_coordinates_async(5.5, 20.0); },
                         alpacacore::AlpacaError::DriverException);
    require_alpaca_error([&] { rig.driver->park(); }, alpacacore::AlpacaError::DriverException);

    CHECK(rig.st->command_count('M') == cancels_before);  // nothing was in flight: nothing to stop
    CHECK(rig.st->goto_count.load() == 0);
    CHECK_FALSE(rig.driver->get_slewing());
    CHECK_FALSE(rig.driver->get_at_park());
    CHECK_FALSE(rig.driver->get_at_home());
}

TEST_CASE("SynScan slot - a refused goto start keeps a MoveAxis in motion reported",
          "[synscan][telescope][async][slot]") {
    refused_start_keeps_move_axis([](alpacacore::TelescopeDriver& d) { d.slew_to_coordinates_async(6.5, 25.0); });
}

TEST_CASE("SynScan slot - a refused park start keeps a MoveAxis in motion reported",
          "[synscan][telescope][async][slot]") {
    refused_start_keeps_move_axis([](alpacacore::TelescopeDriver& d) { d.park(); });
}

TEST_CASE("SynScan slot - a refused pulse timer start stops the axis and clears the pulse",
          "[synscan][telescope][async][slot]") {
    Rig rig;
    const int passthrough_before = rig.st->command_count('P');

    alpacacore::vendor::synscan::seams_for_testing(*rig.driver)
        .pulse_spawn.set([](std::function<void()>) -> std::thread {
            throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
        });
    require_alpaca_error([&] { rig.driver->pulse_guide(0, 2000); }, alpacacore::AlpacaError::DriverException);

    CHECK(rig.st->command_count('P') >= passthrough_before + 2);  // the rate command, then the stop
    CHECK_FALSE(rig.driver->get_is_pulse_guiding());
    CHECK_FALSE(rig.driver->get_slewing());
}

TEST_CASE("SynScan slot - a refused goto-over-goto start restores tracking after the stop",
          "[synscan][telescope][async][slot]") {
    Rig rig;
    rig.driver->set_tracking(true);
    rig.driver->slew_to_coordinates_async(5.5, 20.0);
    REQUIRE(wait_until([&] { return rig.st->goto_count.load() == 1; }, 5s));
    const int tracking_before = rig.st->command_count('T');

    refuse_slot_threads(*rig.driver);
    // The stop is verified on the task clock (#2412).
    CHECK_THROWS_AS(
        alpacacore::test::call_stepping(rig.clock, [&] { rig.driver->slew_to_coordinates_async(6.5, 25.0); }),
        alpacacore::AlpacaException);

    CHECK(rig.st->command_count('T') > tracking_before);  // the stop ended tracking; it is sent again
    CHECK(rig.driver->get_tracking());
}

TEST_CASE("SynScan slot - a refused RA pulse timer start restores tracking after the stop",
          "[synscan][telescope][async][slot]") {
    Rig rig;
    rig.driver->set_tracking(true);
    const int tracking_before = rig.st->command_count('T');

    alpacacore::vendor::synscan::seams_for_testing(*rig.driver)
        .pulse_spawn.set([](std::function<void()>) -> std::thread {
            throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
        });
    CHECK_THROWS_AS(rig.driver->pulse_guide(2, 2000), alpacacore::AlpacaException);

    CHECK(rig.st->command_count('T') > tracking_before);
    CHECK(rig.driver->get_tracking());
}

TEST_CASE("SynScan slot - a refused start whose tracking restore lands clears the unconfirmed flag",
          "[synscan][telescope][async][slot]") {
    Rig rig;
    rig.driver->set_tracking(true);
    alpacacore::vendor::synscan::seams_for_testing(*rig.driver)
        .pulse_spawn.set([](std::function<void()>) -> std::thread {
            throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
        });

    // The RA rate command and its stop replace tracking on the handset, so after this restore fails the handset holds
    // mode 0; the next pulse still restores the mode the client asked for, not that 0.
    rig.st->reject_tracking.store(true);
    CHECK_THROWS_AS(rig.driver->pulse_guide(2, 200), alpacacore::AlpacaException);
    CHECK_FALSE(rig.driver->get_tracking());  // the restore failed: the mount may not be tracking

    rig.st->reject_tracking.store(false);
    const int tracking_before = rig.st->command_count('T');
    CHECK_THROWS_AS(rig.driver->pulse_guide(2, 200), alpacacore::AlpacaException);
    CHECK(rig.st->command_count('T') > tracking_before);
    CHECK(rig.driver->get_tracking());  // the restore landed: the flag clears and the mode is written through
}

TEST_CASE("SynScan slot - a refused RA pulse timer start restores the tracking mode the pulse found",
          "[synscan][telescope][async][slot]") {
    Rig rig;
    rig.driver->set_tracking(true);
    const auto mode = static_cast<char>(rig.st->tracking_mode.load());
    alpacacore::vendor::synscan::seams_for_testing(*rig.driver)
        .pulse_spawn.set([](std::function<void()>) -> std::thread {
            throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
        });
    CHECK_THROWS_AS(rig.driver->pulse_guide(2, 2000), alpacacore::AlpacaException);

    const auto commands = rig.st->command_snapshot();
    const auto last_t = std::find_if(commands.rbegin(), commands.rend(),
                                     [](const std::string& c) { return !c.empty() && c[0] == 'T'; });
    REQUIRE(last_t != commands.rend());
    CHECK(*last_t == std::string{'T', mode});
}

TEST_CASE("SynScan slot - a refused Dec pulse timer start leaves tracking alone", "[synscan][telescope][async][slot]") {
    Rig rig;
    rig.driver->set_tracking(true);
    const int tracking_before = rig.st->command_count('T');
    alpacacore::vendor::synscan::seams_for_testing(*rig.driver)
        .pulse_spawn.set([](std::function<void()>) -> std::thread {
            throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
        });
    CHECK_THROWS_AS(rig.driver->pulse_guide(0, 2000), alpacacore::AlpacaException);

    CHECK(rig.st->command_count('T') == tracking_before);  // a Dec stop does not touch tracking
    CHECK(rig.driver->get_tracking());
}

TEST_CASE("SynScan slot - a refused goto start on an idle mount leaves Slewing and AtHome false",
          "[synscan][telescope][async][slot]") {
    Rig rig;
    refuse_slot_threads(*rig.driver);
    require_alpaca_error([&] { rig.driver->slew_to_coordinates_async(5.5, 20.0); },
                         alpacacore::AlpacaError::DriverException);
    CHECK_FALSE(rig.driver->get_slewing());  // the 8 s start hold is put back too
    CHECK_FALSE(rig.driver->get_at_home());
}

TEST_CASE("SynScan slot - an async goto start sets the target and leaves AtHome false",
          "[synscan][telescope][async][slot]") {
    Rig rig;
    rig.driver->slew_to_coordinates_async(5.5, 20.0);
    CHECK(rig.driver->get_target_right_ascension() == 5.5);
    CHECK(rig.driver->get_target_declination() == 20.0);
    CHECK_FALSE(rig.driver->get_at_home());
    REQUIRE(wait_until([&] { return rig.st->goto_count.load() == 1; }, 5s));
    CHECK_NOTHROW(rig.driver->slew_to_target_async());
}

// The body's GOTO turn comes after AbortSlew claimed the slot: no GOTO goes out.
TEST_CASE("SynScan slot - an async goto overtaken before its wire turn sends no GOTO",
          "[synscan][telescope][async][slot]") {
    Rig rig;
    alpacacore::test::Latch dispatch;
    std::atomic<bool> goto_queued{false};
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*rig.driver, true);
    alpacacore::vendor::synscan::seams_for_testing(*rig.driver).wire_turn_wait.set([&] {
        if (!goto_queued.exchange(true)) {
            dispatch.block();
        } else {
            dispatch.release();  // AbortSlew has claimed the operation
        }
    });
    rig.driver->slew_to_coordinates_async(5.5, 20.0);
    REQUIRE(dispatch.wait_entered());
    alpacacore::test::call_stepping(rig.clock, [&] { rig.driver->abort_slew(); });
    alpacacore::vendor::synscan::seams_for_testing(*rig.driver).wire_turn_wait.set({});
    rig.driver->set_connected(false);  // join the replaced worker before counting all its writes
    CHECK(rig.st->goto_count.load() == 0);
    CHECK(rig.st->command_count('M') == 1);
}

TEST_CASE("SynScan slot - a late Park body cannot release the next Park's motion gate",
          "[synscan][telescope][async][slot]") {
    alpacacore::test::Latch dispatch;
    bool first = true;
    std::atomic<bool> returned{false};
    Rig rig;
    auto& driver = *rig.driver;
    // Hold the first Park before it takes a wire turn. Unpark and the second Park can finish their claims.
    alpacacore::vendor::synscan::seams_for_testing(driver).slew_spawn.set([&](std::function<void()> body) {
        if (!std::exchange(first, false)) return std::thread(std::move(body));
        return std::thread([&, body = std::move(body)] {
            dispatch.block();
            body();
            returned = true;
        });
    });
    driver.park();
    REQUIRE(dispatch.wait_entered());
    alpacacore::test::call_stepping(rig.clock, [&] { driver.unpark(); });
    driver.park();
    REQUIRE(wait_until([&] { return rig.st->goto_count.load() == 1; }, 5s));
    dispatch.release();
    REQUIRE(wait_until([&] { return returned.load(); }, 5s));
    require_alpaca_error([&] { driver.move_axis(1, 0.5); }, alpacacore::AlpacaError::InvalidWhileParked);
}

TEST_CASE("SynScan slot - Unpark ends a failed Park's stop verification without a worker error",
          "[synscan][telescope][async][slot][send-fault]") {
    using SendFault = alpacacore::test::SendFaultGuard<alpacacore::vendor::synscan::SynScanProtocolWrapper>;
    std::atomic<bool> returned{false};
    SendFault fault(EHOSTUNREACH, [](const std::string& command) { return command.starts_with('r'); });
    Rig rig;
    auto& driver = *rig.driver;
    alpacacore::vendor::synscan::seams_for_testing(driver).slew_body_exit.set([&] { returned = true; });
    REQUIRE(rig.clock.wait_for_waiters(1, 5s));  // status poll
    const auto waiters = rig.clock.waiter_threads();
    fault.arm();
    driver.park();
    REQUIRE(wait_until([&] { return rig.st->command_count('M') == 1; }, 5s));
    REQUIRE(fault.failed() == 1);
    REQUIRE(rig.clock.wait_for_waiter_other_than(waiters, 5s));
    alpacacore::test::call_stepping(rig.clock, [&] { driver.unpark(); });
    CHECK_FALSE(driver.get_at_park());
    CHECK_FALSE(driver.get_slewing());
    driver.set_connected(false);  // join the Park body before checking its normal return
    CHECK(returned.load());
}

// A keypad slew's end drops the pulse estimate (the getters serve the mount again) while its override still runs. A
// refused start that replaced nothing must put that state back, not revive the estimate.
TEST_CASE("SynScan slot - a refused goto or Park start does not revive a pulse estimate a keypad slew ended",
          "[synscan][telescope][async][slot]") {
    using SendFault = alpacacore::test::SendFaultGuard<alpacacore::vendor::synscan::SynScanProtocolWrapper>;
    Rig rig;
    auto& driver = *rig.driver;
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(driver, true);
    driver.set_guide_rate({0.0, 7.5 / 3600.0});
    const double mount_dec = driver.get_declination();
    // Name the first pulse's body thread, so the clock is stepped only once that body is parked on it.
    std::promise<std::thread::id> body_thread;
    auto body_id = body_thread.get_future();
    std::atomic<bool> named{false};
    alpacacore::vendor::synscan::seams_for_testing(driver).pulse_spawn.set([&](std::function<void()> body) {
        std::thread thread(std::move(body));
        if (!named.exchange(true)) body_thread.set_value(thread.get_id());
        return thread;
    });
    driver.pulse_guide(0, 1000);  // North: the estimate is 7.5 arcsec up
    REQUIRE(driver.get_declination() != mount_dec);
    REQUIRE(body_id.wait_for(5s) == std::future_status::ready);
    const auto pulse_body = body_id.get();

    rig.st->report_slewing.store(true);
    require_alpaca_error([&] { driver.pulse_guide(0, 100); }, alpacacore::AlpacaError::InvalidOperation);
    rig.st->report_slewing.store(false);
    {
        // The slewing read now sees the keypad slew end and drops the estimate; the rate write fails, so no new one.
        SendFault fault(EHOSTUNREACH, [](const std::string& c) { return !c.empty() && c[0] == 'P'; });
        fault.arm();
        require_alpaca_error([&] { driver.pulse_guide(0, 100); }, alpacacore::AlpacaError::DriverException);
    }
    CHECK(driver.get_declination() == mount_dec);
    REQUIRE(rig.clock.wait_for_waiter_thread(pulse_body, 5s));
    rig.clock.advance(2100ms);  // the first pulse and its completion delay are over; its override still runs
    REQUIRE(rig.clock.wait_for_woken_settled(5s));
    REQUIRE_FALSE(driver.get_is_pulse_guiding());

    refuse_slot_threads(driver);
    SECTION("goto") {
        require_alpaca_error([&] { driver.slew_to_coordinates_async(5.5, 20.0); },
                             alpacacore::AlpacaError::DriverException);
    }
    SECTION("Park") {
        require_alpaca_error([&] { driver.park(); }, alpacacore::AlpacaError::DriverException);
    }
    CHECK(driver.get_declination() == mount_dec);
}

// #4014: Park's GOTO can be refused or lost, so the jog it replaces is stopped first, as for a slew (#3905).
TEST_CASE("SynScan slot - a slew or Park stops the running MoveAxis before its GOTO (#4014)",
          "[synscan][telescope][async][slot][goto-safety]") {
    const auto& [name, command] =
        GENERATE(table<const char*, Command>({{"Park", kPark}, {"async", kSlewAsync}, {"sync", kSlew}}));
    CAPTURE(name);
    Rig rig;
    rig.st->land_on_goto.store(true);
    jog_dec_capped(rig);
    std::atomic<int> stops_at_goto{-1};
    std::atomic<int> stops{0};
    {
        const std::lock_guard<std::mutex> lock(rig.st->before_reply_mutex);
        rig.st->before_reply = [&](const std::string& c) {
            if (is_dec_stop(c)) ++stops;
            const bool go_to = !c.empty() && std::string("rRbB").find(c[0]) != std::string::npos;
            if (int none = -1; go_to) stops_at_goto.compare_exchange_strong(none, stops.load());
        };
    }
    alpacacore::test::call_stepping(rig.clock, [&] { command(*rig.driver); });
    REQUIRE(wait_until([&] { return stops_at_goto.load() >= 0; }, 5s));
    CHECK(stops_at_goto.load() > 0);
    const int sent = stops.load();
    step_virtual(rig.clock, 4s);
    CHECK(stops.load() == sent);  // the jog's cap ended with it
    {
        const std::lock_guard<std::mutex> lock(rig.st->before_reply_mutex);
        rig.st->before_reply = {};
    }
}

// A jog runs until the stop in front of the GOTO, and so does its cap. The cap ends the jog only, not the operation.
TEST_CASE("SynScan slot - the cap of a MoveAxis that a waiting slew or Park replaces ends the jog only (#4014)",
          "[synscan][telescope][async][slot][goto-safety]") {
    const bool park = GENERATE(false, true);
    CAPTURE(park);
    alpacacore::test::Latch body;
    Rig rig;
    const alpacacore::test::ReleaseLatchOnExit release_body{body};
    const auto cap = jog_dec_capped(rig);
    std::atomic<bool> cap_reported{false};
    const alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Info, [&](auto, std::string_view message) {
        if (message.find("the driver stopped it") != std::string_view::npos) cap_reported = true;
    });
    alpacacore::vendor::synscan::seams_for_testing(*rig.driver).slew_spawn.set(alpacacore::test::spawn_held_by(body));
    (park ? kPark : kSlewAsync)(*rig.driver);
    REQUIRE(body.wait_entered());
    REQUIRE(alpacacore::test::step_until(rig.clock, [&] { return cap_reported.load(); }, {.on_thread = cap}));
    CHECK(dec_stops(rig) > 0);
    CHECK(rig.driver->get_slewing());  // throws for a stored error
    body.release();
    CHECK(wait_until([&] { return rig.st->goto_count.load() == 1; }, 5s));
}

// The cap has sent its stop when a blocking slew waits for the wire. The slew owns Slewing from its claim, not from the
// end of its GOTO.
TEST_CASE("SynScan slot - the cap of a MoveAxis that a waiting blocking slew replaces ends the jog only (#4014)",
          "[synscan][telescope][slot][goto-safety]") {
    Rig rig;
    rig.st->land_on_goto.store(true);
    const auto cap = jog_dec_capped(rig);
    REQUIRE(alpacacore::test::step_until(rig.clock, [&] { return dec_stops(rig) > 0; }, {.on_thread = cap}));
    REQUIRE(rig.clock.wait_for_waiter_thread(cap, 5s));  // between the reads that verify its stop
    std::atomic<bool> cap_reported{false};
    const alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Info, [&](auto, std::string_view message) {
        if (message.find("the driver stopped it") != std::string_view::npos) cap_reported = true;
    });
    bool ended = false;
    std::string error;
    auto& wire_turn_wait = alpacacore::vendor::synscan::seams_for_testing(*rig.driver).wire_turn_wait;
    std::atomic<bool> held{false};
    wire_turn_wait.set([&] {  // on the thread of the slew, with no driver lock held
        if (held.exchange(true)) return;
        ended = alpacacore::test::step_until(rig.clock, [&] { return cap_reported.load(); }, {.on_thread = cap});
        alpacacore::test::error_code_of([&] { (void)rig.driver->get_slewing(); }, &error);
    });
    CHECK_NOTHROW(alpacacore::test::call_stepping(rig.clock, [&] { kSlew(*rig.driver); }));
    wire_turn_wait.set({});
    CHECK(ended);
    CHECK(error == "");
    CHECK(rig.st->goto_count.load() == 1);
    CHECK_FALSE(rig.driver->get_slewing());  // throws for a stored error
}

TEST_CASE("SynScan slot - a Park that cannot stop the running MoveAxis sends no GOTO (#4014)",
          "[synscan][telescope][async][slot][goto-safety][send-fault]") {
    using SendFault = alpacacore::test::SendFaultGuard<alpacacore::vendor::synscan::SynScanProtocolWrapper>;
    const bool all_stops_lost = GENERATE(false, true);
    CAPTURE(all_stops_lost);
    std::atomic<int> cancels{0};
    SendFault fault(EHOSTUNREACH, [&](const std::string& c) { return c == "M" && (cancels++ == 0 || all_stops_lost); });
    Rig rig;
    jog_dec_capped(rig);
    fault.arm();
    rig.driver->park();
    std::string error;
    const auto failed = [&] {
        return alpacacore::test::error_code_of([&] { (void)rig.driver->get_slewing(); }, &error) != 0;
    };
    REQUIRE(alpacacore::test::step_until(rig.clock, failed, {.step = 50ms}));
    CHECK(error.find("the running MoveAxis could not be stopped") != std::string::npos);
    CHECK(rig.st->goto_count.load() == 0);
    CHECK_FALSE(rig.driver->get_at_park());
    if (all_stops_lost) {  // the axis may still turn: the jog keeps its flag
        CHECK(error.find("may still be moving") != std::string::npos);
        require_alpaca_error([&] { rig.driver->pulse_guide(0, 100); }, alpacacore::AlpacaError::InvalidOperation);
    } else {  // the stop of the failure ended the jog
        CHECK(error.find("may still be moving") == std::string::npos);
        CHECK_NOTHROW(rig.driver->pulse_guide(0, 100));
    }
    fault.disarm();
}

TEST_CASE("SynScan slot - Unpark before the Park's GOTO ends the MoveAxis that the Park replaces (#4014)",
          "[synscan][telescope][async][slot][goto-safety]") {
    alpacacore::test::Latch body;
    Rig rig;
    const alpacacore::test::ReleaseLatchOnExit release_body{body};
    jog_dec_capped(rig);
    alpacacore::vendor::synscan::seams_for_testing(*rig.driver).slew_spawn.set(alpacacore::test::spawn_held_by(body));
    rig.driver->park();
    REQUIRE(body.wait_entered());
    alpacacore::test::call_stepping(rig.clock, [&] { rig.driver->unpark(); });
    CHECK_FALSE(rig.driver->get_slewing());
    const int stops = dec_stops(rig);
    step_virtual(rig.clock, 4s);
    CHECK(dec_stops(rig) == stops);
    CHECK_FALSE(rig.driver->get_slewing());
}

// The stops in front of the GOTO are on the wire when the client starts a new jog. A GOTO sent now would end it.
TEST_CASE("SynScan slot - a slew that loses the mount during its MoveAxis stops sends no GOTO (#4014)",
          "[synscan][telescope][async][slot][goto-safety]") {
    alpacacore::test::Latch cancel;
    std::atomic<bool> held{false};
    std::atomic<bool> returned{false};
    Rig rig;
    const alpacacore::test::ReleaseLatchOnExit release_cancel{cancel};
    auto& seams = alpacacore::vendor::synscan::seams_for_testing(*rig.driver);
    jog_dec_capped(rig);
    {
        const std::lock_guard<std::mutex> lock(rig.st->before_reply_mutex);
        rig.st->before_reply = [&](const std::string& c) {
            if (c == "M" && !held.exchange(true)) cancel.block();
        };
    }
    seams.slew_body_exit.set([&] { returned = true; });
    rig.driver->slew_to_coordinates_async(5.5, 20.0);
    REQUIRE(cancel.wait_entered());
    seams.wire_turn_wait.set([&] { cancel.release(); });
    rig.driver->move_axis(1, 0.25);  // claims the axis, then waits for its wire turn
    seams.wire_turn_wait.set({});
    REQUIRE(wait_until([&] { return returned.load(); }, 5s));
    CHECK(rig.st->goto_count.load() == 0);
    CHECK(rig.driver->get_slewing());
    const int stops = dec_stops(rig);
    CHECK(alpacacore::test::step_until(rig.clock, [&] { return dec_stops(rig) > stops; }));  // its cap still runs
    {
        const std::lock_guard<std::mutex> lock(rig.st->before_reply_mutex);
        rig.st->before_reply = {};
    }
}

// The stops in front of the GOTO end both jogs, also when a MoveAxis on one axis takes the slew over meanwhile.
TEST_CASE("SynScan slot - a MoveAxis over a slew leaves no jog on the axis that the slew stopped (#4014)",
          "[synscan][telescope][async][slot][goto-safety]") {
    alpacacore::test::Latch cancel;
    std::atomic<bool> held{false};
    std::atomic<bool> returned{false};
    Rig rig;
    const alpacacore::test::ReleaseLatchOnExit release_cancel{cancel};
    auto& seams = alpacacore::vendor::synscan::seams_for_testing(*rig.driver);
    rig.driver->move_axis(0, 0.5);
    rig.driver->move_axis(1, 0.5);
    {
        const std::lock_guard<std::mutex> lock(rig.st->before_reply_mutex);
        rig.st->before_reply = [&](const std::string& c) {
            if (c == "M" && !held.exchange(true)) cancel.block();
        };
    }
    seams.slew_body_exit.set([&] { returned = true; });
    rig.driver->slew_to_coordinates_async(5.5, 20.0);
    REQUIRE(cancel.wait_entered());
    seams.wire_turn_wait.set([&] { cancel.release(); });
    rig.driver->move_axis(1, 0.25);  // claims Dec, then waits for its wire turn
    seams.wire_turn_wait.set({});
    REQUIRE(wait_until([&] { return returned.load(); }, 5s));
    CHECK(rig.driver->get_slewing());  // Dec
    rig.driver->move_axis(1, 0.0);
    CHECK_FALSE(rig.driver->get_slewing());
    {
        const std::lock_guard<std::mutex> lock(rig.st->before_reply_mutex);
        rig.st->before_reply = {};
    }
}

namespace {

// `command` over a Dec jog of a handset that answers nothing, up to the first exchange after the stops that waits for
// an answer: the tracking restore, or the GOTO with tracking off. The returned call ends with the session.
std::future<int> replace_jog_of_silent_handset(Rig& rig, const Command& command, bool tracking = true) {
    alpacacore::test::call_stepping(rig.clock, [&] { rig.driver->set_tracking(tracking); });
    jog_dec_capped(rig);
    auto& asked = rig.st->received(tracking ? 'T' : 'r');
    const int before = asked.load();
    rig.st->silent.store(true);
    auto call = std::async(std::launch::async,
                           [&rig, &command] { return alpacacore::test::error_code_of([&] { command(*rig.driver); }); });
    CHECK(wait_until([&] { return asked.load() > before; }, 5s));  // no REQUIRE: only a Disconnect ends a blocking slew
    return call;
}

}  // namespace

// The stops go out blind. Only an answer after them says that the handset took them, so until then the jog keeps its
// flag, and the Disconnect sends the stop again or owes it.
TEST_CASE("SynScan slot - a Disconnect during unanswered stops in front of a GOTO stops the axis (#4014)",
          "[synscan][telescope][async][slot][goto-safety]") {
    const auto& [name, command, tracking] = GENERATE(table<const char*, Command, bool>(
        {{"Park", kPark, true}, {"Park", kPark, false}, {"async", kSlewAsync, true}, {"sync", kSlew, true}}));
    const bool answers_the_disconnect = GENERATE(true, false);
    CAPTURE(name, tracking, answers_the_disconnect);
    Rig rig;
    auto call = replace_jog_of_silent_handset(rig, command, tracking);
    CHECK(dec_stops(rig) == 0);  // the handset took none of them
    if (answers_the_disconnect) rig.st->silent.store(false);
    rig.driver->set_connected(false);
    REQUIRE(call.wait_for(10s) == std::future_status::ready);
    CHECK((dec_stops(rig) > 0) == answers_the_disconnect);
    rig.st->silent.store(false);
    const int cancels = rig.st->command_count('M');
    alpacacore::test::call_stepping(rig.clock, [&] { rig.driver->set_connected(true); });
    // The stop that the session owes: the Disconnect's without an answer, or the one after a GOTO without an answer,
    // which no check has verified (#4029).
    CHECK((rig.st->command_count('M') > cancels) == (!answers_the_disconnect || !tracking));
    CHECK_FALSE(rig.driver->get_slewing());
    CHECK(rig.st->goto_count.load() == 0);
}

TEST_CASE("SynScan slot - a GOTO lost after unanswered stops leaves the MoveAxis its cap (#4014)",
          "[synscan][telescope][async][slot][goto-safety]") {
    Rig rig;
    CHECK(replace_jog_of_silent_handset(rig, kSlewAsync).get() == 0);
    const auto failed = [&] { return alpacacore::test::error_code_of([&] { (void)rig.driver->get_slewing(); }) != 0; };
    REQUIRE(wait_until(failed, 10s));
    rig.st->silent.store(false);
    CHECK(alpacacore::test::step_until(rig.clock, [&] { return dec_stops(rig) > 0; }));
    CHECK(rig.st->goto_count.load() == 0);
}

TEST_CASE("SynScan slot - an accepted GOTO ends the MoveAxis whose stops were not answered (#4014)",
          "[synscan][telescope][async][slot][goto-safety]") {
    Rig rig;
    rig.st->land_on_goto.store(true);
    jog_dec_capped(rig);
    rig.st->reject_tracking.store(true);
    kSlewAsync(*rig.driver);
    REQUIRE(wait_until([&] { return rig.st->goto_count.load() == 1; }, 5s));
    const int stops = dec_stops(rig);
    REQUIRE(alpacacore::test::step_until(rig.clock, [&] { return !rig.driver->get_slewing(); }));
    step_virtual(rig.clock, 4s);
    CHECK(dec_stops(rig) == stops);  // the jog's cap ended with it
    CHECK_FALSE(rig.driver->get_slewing());
}
