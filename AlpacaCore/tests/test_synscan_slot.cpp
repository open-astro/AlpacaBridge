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
#include <functional>
#include <future>
#include <memory>
#include <mutex>
#include <string>
#include <system_error>
#include <thread>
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
    alpacacore::vendor::synscan::set_slew_spawn_for_testing(driver, [](std::function<void()>) -> std::thread {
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

// The rate-0 frames that the handset took for `axis`.
int axis_stops(Rig& rig, int axis) {
    const auto log = rig.st->command_snapshot();
    return static_cast<int>(std::count_if(log.begin(), log.end(), [axis](const std::string& c) {
        return c.size() >= 6 && c[0] == 'P' && c[2] == 16 + axis && c[4] == 0 && c[5] == 0;
    }));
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
}

struct BeforeReply {
    Rig& rig;
    BeforeReply(Rig& r, std::function<void(const std::string&)> hook) : rig(r) { set(std::move(hook)); }
    ~BeforeReply() { set({}); }
    BeforeReply(const BeforeReply&) = delete;
    BeforeReply& operator=(const BeforeReply&) = delete;
    void set(std::function<void(const std::string&)> hook) const {
        const std::lock_guard<std::mutex> lock(rig.st->before_reply_mutex);
        rig.st->before_reply = std::move(hook);
    }
};

}  // namespace

TEST_CASE("SynScan slot - a refused goto start stops the mount when it replaced a goto",
          "[synscan][telescope][async][slot]") {
    refused_slot_start_stops_mount([](alpacacore::TelescopeDriver& d) { d.slew_to_coordinates_async(6.5, 25.0); });
}

TEST_CASE("SynScan slot - a refused park start stops the mount when it replaced a goto",
          "[synscan][telescope][async][slot]") {
    refused_slot_start_stops_mount([](alpacacore::TelescopeDriver& d) { d.park(); });
}

TEST_CASE("SynScan slot - disconnect during a refused start's verified stop preserves the start error",
          "[synscan][telescope][async][slot]") {
    Rig rig;
    rig.driver->slew_to_coordinates_async(5.5, 20.0);
    REQUIRE(wait_until([&] { return rig.st->goto_count.load() == 1; }, 5s));
    refuse_slot_threads(*rig.driver);
    std::atomic<bool> closing{false};
    alpacacore::vendor::synscan::set_closing_hook_for_testing(*rig.driver, [&] { closing = true; });
    std::atomic<bool> refusal_done{false};
    int refusal_code = 0;
    std::string refusal_message;
    std::jthread refusal([&] {
        refusal_code = alpacacore::test::error_code_of([&] { rig.driver->slew_to_coordinates_async(6.5, 25.0); },
                                                       &refusal_message);
        refusal_done = true;
    });
    const bool in_verifier = rig.clock.wait_for_waiter_thread(refusal.get_id(), 5s);
    const int cancels = rig.st->command_count('M');
    std::jthread disconnect([&] { rig.driver->set_connected(false); });
    const bool closing_during_stop = wait_until([&] { return closing.load(); }, 5s);
    const bool completed = rig.clock.drain_until([&] { return refusal_done.load(); }, 100ms, 5s);
    refusal.join();
    disconnect.join();
    alpacacore::vendor::synscan::set_closing_hook_for_testing(*rig.driver, {});
    REQUIRE(in_verifier);
    CHECK(closing_during_stop);
    CHECK(completed);
    CHECK(cancels == 1);
    CHECK(refusal_code == alpacacore::AlpacaError::DriverException);
    CHECK(refusal_message.find("start") != std::string::npos);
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

    alpacacore::vendor::synscan::set_pulse_spawn_for_testing(*rig.driver, [](std::function<void()>) -> std::thread {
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

    alpacacore::vendor::synscan::set_pulse_spawn_for_testing(*rig.driver, [](std::function<void()>) -> std::thread {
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
    alpacacore::vendor::synscan::set_pulse_spawn_for_testing(*rig.driver, [](std::function<void()>) -> std::thread {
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
    alpacacore::vendor::synscan::set_pulse_spawn_for_testing(*rig.driver, [](std::function<void()>) -> std::thread {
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
    alpacacore::vendor::synscan::set_pulse_spawn_for_testing(*rig.driver, [](std::function<void()>) -> std::thread {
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
    alpacacore::vendor::synscan::set_wire_turn_wait_hook_for_testing(*rig.driver, [&] {
        if (!goto_queued.exchange(true)) {
            dispatch.block();
        } else {
            dispatch.release();  // AbortSlew has claimed the operation
        }
    });
    rig.driver->slew_to_coordinates_async(5.5, 20.0);
    REQUIRE(dispatch.wait_entered());
    alpacacore::test::call_stepping(rig.clock, [&] { rig.driver->abort_slew(); });
    alpacacore::vendor::synscan::set_wire_turn_wait_hook_for_testing(*rig.driver, {});
    rig.driver->set_connected(false);  // join the replaced worker before counting all its writes
    CHECK(rig.st->goto_count.load() == 0);
    CHECK(rig.st->command_count('M') == 1);
}

// A keypad slew's end drops the pulse estimate (the getters serve the mount again) while its override still runs. A
// refused goto start that replaced nothing must put that state back, not revive the estimate.
TEST_CASE("SynScan slot - a refused goto start does not revive a pulse estimate a keypad slew ended",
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
    alpacacore::vendor::synscan::set_pulse_spawn_for_testing(driver, [&](std::function<void()> body) {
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
    require_alpaca_error([&] { driver.slew_to_coordinates_async(5.5, 20.0); },
                         alpacacore::AlpacaError::DriverException);
    CHECK(driver.get_declination() == mount_dec);
}

// A MoveAxis has no end of its own, so the Disconnect stops it. A GOTO ends by itself and runs on.
TEST_CASE("SynScan slot - a Disconnect stops a running MoveAxis and leaves a GOTO alone (#4014)",
          "[synscan][telescope][slot][goto-safety]") {
    Rig rig;
    rig.driver->set_tracking(true);
    SECTION("MoveAxis on RA: that axis is stopped and tracking is given back") {
        rig.driver->move_axis(0, 0.5);
        const int ra_stops = axis_stops(rig, 0);
        const int dec_stops = axis_stops(rig, 1);
        REQUIRE(rig.st->tracking_mode.load() == 0);
        rig.driver->set_connected(false);
        CHECK(axis_stops(rig, 0) > ra_stops);
        CHECK(axis_stops(rig, 1) == dec_stops);
        CHECK(rig.st->tracking_mode.load() != 0);
    }
    SECTION("GOTO") {
        rig.st->goto_never_ends.store(true);
        rig.driver->slew_to_coordinates_async(5.5, 20.0);
        REQUIRE(wait_until([&] { return rig.st->goto_count.load() == 1; }, 5s));
        const int cancels = rig.st->command_count('M');
        const int passthroughs = rig.st->command_count('P');
        rig.driver->set_connected(false);
        CHECK(rig.st->command_count('M') == cancels);
        CHECK(rig.st->command_count('P') == passthroughs);
    }
}

TEST_CASE("SynScan slot - a Disconnect that cannot send the MoveAxis stop owes it to the next Connect (#4014)",
          "[synscan][telescope][slot][goto-safety][send-fault]") {
    using SendFault = alpacacore::test::SendFaultGuard<alpacacore::vendor::synscan::SynScanProtocolWrapper>;
    SendFault fault(EHOSTUNREACH, [](const std::string& c) { return !c.empty() && c[0] == 'P'; });
    Rig rig;
    rig.driver->move_axis(1, 0.5);
    const int stops = axis_stops(rig, 1);
    fault.arm();
    rig.driver->set_connected(false);
    fault.disarm();
    CHECK(fault.failed() > 0);
    CHECK(axis_stops(rig, 1) == stops);
    alpacacore::test::call_stepping(rig.clock, [&] { rig.driver->set_connected(true); });
    CHECK(axis_stops(rig, 1) > stops);
    CHECK_FALSE(rig.driver->get_slewing());
}

// A handset that is busy with an interrupted body's commands can miss one. The echo that does not come back says so.
TEST_CASE("SynScan slot - a Disconnect whose echo is lost sends the MoveAxis stop again (#4014)",
          "[synscan][telescope][async][slot][goto-safety]") {
    Rig rig;
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*rig.driver, true);
    rig.driver->move_axis(1, 0.5);
    const int stops = axis_stops(rig, 1);
    std::atomic<int> echoes{0};
    {
        const BeforeReply hook(rig, [&](const std::string& c) { rig.st->silent = c[0] == 'K' && ++echoes == 1; });
        rig.driver->set_connected(false);
    }
    rig.st->silent = false;
    CHECK(echoes.load() == 2);
    CHECK(axis_stops(rig, 1) > stops);
    const int cancels = rig.st->command_count('M');
    alpacacore::test::call_stepping(rig.clock, [&] { rig.driver->set_connected(true); });
    CHECK(rig.st->command_count('M') == cancels);  // nothing owed
}
