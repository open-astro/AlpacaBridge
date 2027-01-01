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

// open-astro#575, SynScan: the async slew task dispatches the GOTO on its own
// thread; a handset that never acknowledges it made the task log "Async slew
// dispatch failed" and drop Slewing to false -- a silent no-op to the client.
// The next Slewing read must return an Alpaca error instead (see
// test_skywatcher_async_slew_failure.cpp for the contract reference).

#include <alpacacore/telescope_driver.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/link_health.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/util/motion_guards.h>
#include <alpacacore/vendor/synscan/synscan_protocol_wrapper.h>
#include <alpacacore/vendor/synscan/synscan_telescope_driver.h>

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <condition_variable>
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
#include <string_view>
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

// This file's handset: a GOTO lands on its aim (a case may turn land_on_goto off), and the mount starts at
// 12AB0500,20000500.
std::shared_ptr<FakeSynScanHandset> make_handset(
    alpacacore::util::TaskClock& clock = alpacacore::util::default_task_clock()) {
    return std::make_shared<FakeSynScanHandset>(clock, SynScanGotoLanding::OnTarget, "12AB0500,20000500#");
}

alpacacore::vendor::synscan::ConnectionInfo endpoint(int port, int timeout_ms = 1000) {
    alpacacore::vendor::synscan::ConnectionInfo info;
    info.type = alpacacore::vendor::synscan::ConnectionType::Network;
    info.host = "127.0.0.1";
    info.tcp_port = port;
    info.response_timeout_ms = timeout_ms;
    return info;
}

// step_until() with the limit as a step count.
bool advance_until(alpacacore::test::FakeTaskClock& clock, const std::function<bool()>& pred,
                   std::chrono::milliseconds step = std::chrono::milliseconds(250), int max_steps = 200) {
    return alpacacore::test::step_until(clock, pred, {.step = step, .limit = step * max_steps});
}

// Starts a 200 ms East (RA) pulse and waits, in real time, until the pulse's stop body is parked on the clock.
// advance_until() alone meets any clock waiter, and the status poll is always parked there, so on a loaded runner the
// clock could step past the whole IsPulseGuiding window before the body had started its wait. The body then never ran:
// a check that read the handset after the pulse missed its end, or passed without it when the case expected no
// tracking command.
// Each call installs its own hook and names the first thread spawned through it, which is this call's pulse body
// (pulse_guide() spawns one thread per pulse), so a case may call it once per pulse on the same driver. A pulse started
// afterwards with a bare pulse_guide() runs through the stale hook unnamed and gets no rendezvous: start every pulse a
// case steps the clock through with this helper.
void start_ra_pulse_parked(alpacacore::test::FakeTaskClock& clock, alpacacore::TelescopeDriver& driver) {
    auto body_thread = std::make_shared<std::promise<std::thread::id>>();
    auto body_id = body_thread->get_future();
    auto named = std::make_shared<std::atomic<bool>>(false);
    alpacacore::vendor::synscan::seams_for_testing(driver).pulse_spawn.set(
        [body_thread, named](std::function<void()> body) {
            std::thread thread(std::move(body));
            if (!named->exchange(true)) {
                body_thread->set_value(thread.get_id());
            }
            return thread;
        });
    driver.pulse_guide(2, 200);  // East, RA
    REQUIRE(body_id.wait_for(std::chrono::seconds(5)) == std::future_status::ready);
    REQUIRE(clock.wait_for_waiter_thread(body_id.get(), std::chrono::milliseconds(5000)));
}

// Names the next body the slew slot starts: the future holds its thread once the call that starts it has returned.
std::future<std::thread::id> name_next_slew_body(alpacacore::TelescopeDriver& driver) {
    auto body_thread = std::make_shared<std::promise<std::thread::id>>();
    auto body_id = body_thread->get_future();
    auto named = std::make_shared<std::atomic<bool>>(false);
    alpacacore::vendor::synscan::seams_for_testing(driver).slew_spawn.set(
        [body_thread, named](std::function<void()> body) {
            std::thread thread(std::move(body));
            if (!named->exchange(true)) {
                body_thread->set_value(thread.get_id());
            }
            return thread;
        });
    return body_id;
}

// Starts the async GOTO and returns once its body is parked on the clock, so its GOTO is on the wire and the work it
// does after the send is done: a case that then fixes the handset's state and polls once is not overwritten by the
// body.
void start_slew_parked(alpacacore::test::FakeTaskClock& clock, alpacacore::TelescopeDriver& driver, double ra_hours,
                       double dec_degrees) {
    auto body_id = name_next_slew_body(driver);
    driver.slew_to_coordinates_async(ra_hours, dec_degrees);
    REQUIRE(body_id.wait_for(std::chrono::seconds(5)) == std::future_status::ready);
    REQUIRE(clock.wait_for_waiter_thread(body_id.get(), std::chrono::milliseconds(5000)));
}

// advance_until() for one task: a step waits only for `body` to be parked on the clock, up to 20 s of real time
// (#3357).
bool advance_body_until(alpacacore::test::FakeTaskClock& clock, std::thread::id body, const std::function<bool()>& pred,
                        std::chrono::milliseconds step = std::chrono::milliseconds(250), int max_steps = 200) {
    return alpacacore::test::step_until(
        clock, pred,
        {.step = step, .limit = step * max_steps, .rendezvous = std::chrono::seconds(20), .on_thread = body});
}

// AbortSlew over a moving mount, returning the thread of the stop check it starts on the slew slot (#3202).
std::thread::id abort_slew_named(alpacacore::TelescopeDriver& driver) {
    auto verify = name_next_slew_body(driver);
    REQUIRE_NOTHROW(driver.abort_slew());
    REQUIRE(verify.wait_for(std::chrono::seconds(5)) == std::future_status::ready);
    return verify.get();
}

// Steps the clock until the pulse is over: its IsPulseGuiding window has closed and `ended` (the command that ends the
// pulse has reached the handset) holds, so a slow stop exchange cannot be read half done.
bool advance_until_pulse_ended(alpacacore::test::FakeTaskClock& clock, alpacacore::TelescopeDriver& driver,
                               const std::function<bool()>& ended) {
    return advance_until(clock, [&] { return !driver.get_is_pulse_guiding() && ended(); });
}

// Steps the fake clock through `span` of virtual time, as advance_until() does.
void advance_for(alpacacore::test::FakeTaskClock& clock, std::chrono::nanoseconds span,
                 std::chrono::milliseconds step = std::chrono::milliseconds(100)) {
    const auto until = clock.now() + span;
    REQUIRE(advance_until(clock, [&] { return clock.now() >= until; }, step, 1000));
}

// The driver on a caller-owned task clock, so a case steps its waits with advance_until() instead of sleeping.
std::unique_ptr<alpacacore::TelescopeDriver> make_driver(int port, alpacacore::util::TaskClock& clock,
                                                         int timeout_ms = 1000) {
    return alpacacore::vendor::synscan::create_synscan_telescope_with_site(
        0, endpoint(port, timeout_ms), alpacacore::vendor::synscan::SynScanVersion::V4, std::nullopt, std::nullopt,
        std::nullopt, std::nullopt, alpacacore::vendor::synscan::SynScanAlignmentSetting::Auto, clock);
}

// Runs a blocking driver call on its own thread, stepping the clock until it returns, then rethrows what it threw.
// `started` (optional) must hold, on real time, before the first step: a task parked on the clock from before the
// call (a pulse timer the call reaps) would otherwise satisfy the rendezvous while the call is still on the socket,
// and virtual time would run ahead of it.
template <typename Fn>
void run_virtual(alpacacore::test::FakeTaskClock& clock, Fn&& fn, const std::function<bool()>& started = nullptr) {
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
    const bool began = !started || wait_until([&] { return started() || done.load(); }, 5s);
    const bool finished = began && advance_until(clock, [&] { return done.load(); });
    // Releases a hung caller (it may park again) so the thread can join.
    alpacacore::test::join_or_abort(caller, [&] { return done.load(); }, clock, std::chrono::hours(1));
    REQUIRE(began);
    REQUIRE(finished);
    if (error) std::rethrow_exception(error);
}

bool is_variable_rate_command(const std::string& command, int device) {
    return command.size() >= 6 && command[0] == 'P' && command[1] == 3 &&
           static_cast<unsigned char>(command[2]) == device;
}

bool is_zero_rate_command(const std::string& command) {
    return command.size() >= 6 && command[4] == 0 && command[5] == 0;
}

int last_goto_index(const std::vector<std::string>& commands) {
    int result = -1;
    for (std::size_t i = 0; i < commands.size(); ++i) {
        if (!commands[i].empty() && (commands[i][0] == 'r' || commands[i][0] == 'R')) {
            result = static_cast<int>(i);
        }
    }
    return result;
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

TEST_CASE("SynScan async - a GOTO the handset never acknowledges surfaces through Slewing (#575)",
          "[synscan][telescope][async][slewfailure]") {
    auto st = make_handset();
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::synscan::create_synscan_telescope(
        0, endpoint(server.port()), alpacacore::vendor::synscan::SynScanVersion::V4);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));

    st->reject_goto.store(true);
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(5.5, 20.0));
    // True: published before the task ran. Threw: the task won mutex_ first
    // and its dispatch already failed -- never a silent False.
    const SlewingRead first = read_slewing(*driver);
    REQUIRE((first == SlewingRead::True || first == SlewingRead::Threw));

    // The dispatch times out on the task thread. Today Slewing then reads
    // FALSE as if the mount had arrived; it must read as an error.
    std::string message;
    REQUIRE(wait_until([&] { return read_slewing(*driver, &message) == SlewingRead::Threw; }, 10s));
    CHECK_FALSE(message.empty());
    CHECK(message.find("Slew") != std::string::npos);
    CHECK(read_slewing(*driver) == SlewingRead::Threw);  // preserved, not one-shot

    // A retried initiator against a responsive handset clears it.
    st->reject_goto.store(false);
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(5.5, 20.0));
    CHECK(read_slewing(*driver) == SlewingRead::True);
    REQUIRE(wait_until([&] { return st->goto_count.load() == 1; }, 5s));
    REQUIRE(wait_until([&] { return read_slewing(*driver) == SlewingRead::False; }, 15s));
    driver->set_connected(false);
}

TEST_CASE("SynScan MoveAxis - a dispatch on a reset connection loses the link at once",
          "[synscan][telescope][async][slewfailure]") {
    auto st = make_handset();
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    alpacacore::test::CountedBodies slew_bodies;  // the failed GOTO body publishes its error before it returns (#4039)
    auto driver = alpacacore::vendor::synscan::create_synscan_telescope(
        0, endpoint(server.port()), alpacacore::vendor::synscan::SynScanVersion::V4);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    alpacacore::vendor::synscan::seams_for_testing(*driver).slew_spawn.set(slew_bodies.factory());
    // A status poll that meets the reset first latches the lost link, and MoveAxis then refuses with NotConnected
    // before it dispatches (#2795). Paused here, well before the drop, so the dispatch is what meets the reset.
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);

    st->reject_goto.store(true);
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(5.5, 20.0));
    // The old 50 ms cadence, kept on purpose: this case races the 1 s status poll for the reset (#2795), and polling
    // every 1 ms drops the connections sooner after the refusal, which made it lose that race about four times as
    // often.
    bool refused = false;
    for (int i = 0; i < 200 && !(refused = read_slewing(*driver) == SlewingRead::Threw); ++i) {
        std::this_thread::sleep_for(50ms);
    }
    REQUIRE(refused);
    REQUIRE(slew_bodies.ended());

    st->reject_goto.store(false);
    REQUIRE(server.drop_connections());
    try {
        driver->move_axis(0, 1.0);
        FAIL("MoveAxis returned although the handset did not answer");
    } catch (const alpacacore::AlpacaException& ex) {
        CHECK(ex.error_code() == alpacacore::AlpacaError::DriverException);
    }
    // The reset connection is a lost link at once (decision 0009 rule 2a, #2718): Slewing answers NotConnected.
    CHECK(read_slewing(*driver) == SlewingRead::ThrewOther);
    driver->set_connected(false);
}

TEST_CASE("SynScan MoveAxis - successful dispatch clears a stored slew error",
          "[synscan][telescope][async][slewfailure]") {
    auto st = make_handset();
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::synscan::create_synscan_telescope(
        0, endpoint(server.port()), alpacacore::vendor::synscan::SynScanVersion::V4);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));

    st->reject_goto.store(true);
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(5.5, 20.0));
    REQUIRE(wait_until([&] { return read_slewing(*driver) == SlewingRead::Threw; }, 10s));

    st->reject_goto.store(false);
    REQUIRE_NOTHROW(driver->move_axis(0, 1.0));
    CHECK(driver->get_slewing());
    REQUIRE_NOTHROW(driver->move_axis(0, 0.0));
    CHECK_FALSE(driver->get_slewing());
    driver->set_connected(false);
}

TEST_CASE("SynScan Park - a Park start clears a stored slew error", "[synscan][telescope][async][slewfailure]") {
    auto st = make_handset();
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::synscan::create_synscan_telescope(
        0, endpoint(server.port()), alpacacore::vendor::synscan::SynScanVersion::V4);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));

    // The body stores its error before it returns, and SetPark is refused while the slew slot still runs a body
    // (#2412).
    std::atomic<bool> body_returned{false};
    alpacacore::vendor::synscan::seams_for_testing(*driver).slew_spawn.set([&](std::function<void()> body) {
        return std::thread([&, body = std::move(body)] {
            body();
            body_returned = true;
        });
    });
    st->reject_goto.store(true);
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(5.5, 20.0));
    REQUIRE(wait_until([&] { return read_slewing(*driver) == SlewingRead::Threw; }, 10s));
    REQUIRE(wait_until([&] { return body_returned.load(); }, 10s));

    st->reject_goto.store(false);
    driver->set_park();
    REQUIRE_NOTHROW(driver->park());
    CHECK(read_slewing(*driver) == SlewingRead::True);  // parking, not the old GOTO's failure
    driver->set_connected(false);
}

TEST_CASE("SynScan Unpark - a no-op Unpark clears a stored slew error", "[synscan][telescope][async][slewfailure]") {
    auto st = make_handset();
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::synscan::create_synscan_telescope(
        0, endpoint(server.port()), alpacacore::vendor::synscan::SynScanVersion::V4);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));

    st->reject_goto.store(true);
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(5.5, 20.0));
    REQUIRE(wait_until([&] { return read_slewing(*driver) == SlewingRead::Threw; }, 10s));

    REQUIRE_NOTHROW(driver->unpark());
    CHECK(read_slewing(*driver) == SlewingRead::False);
    driver->set_connected(false);
}

TEST_CASE("SynScan async - AbortSlew clears a stored slew failure (#575)", "[synscan][telescope][async][slewfailure]") {
    auto st = make_handset();
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::synscan::create_synscan_telescope(
        0, endpoint(server.port()), alpacacore::vendor::synscan::SynScanVersion::V4);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));

    // The body stores its error before it returns, and AbortSlew verifies a stop whenever the slew slot still runs a
    // body (#2412): reading Threw is not enough, wait for the body itself to end so the abort is a plain no-op send.
    std::atomic<bool> body_returned{false};
    alpacacore::vendor::synscan::seams_for_testing(*driver).slew_spawn.set([&](std::function<void()> body) {
        return std::thread([&, body = std::move(body)] {
            body();
            body_returned = true;
        });
    });
    st->reject_goto.store(true);
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(5.5, 20.0));
    REQUIRE(wait_until([&] { return read_slewing(*driver) == SlewingRead::Threw; }, 10s));
    REQUIRE(wait_until([&] { return body_returned.load(); }, 10s));

    REQUIRE_NOTHROW(driver->abort_slew());
    CHECK(read_slewing(*driver) == SlewingRead::False);
    driver->set_connected(false);
}

TEST_CASE("SynScan async - AbortSlew fences a pending GOTO", "[synscan][telescope][async][abort]") {
    auto st = make_handset();
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::synscan::create_synscan_telescope(
        0, endpoint(server.port()), alpacacore::vendor::synscan::SynScanVersion::V4);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));

    for (int i = 0; i < 50; ++i) {
        REQUIRE_NOTHROW(driver->slew_to_coordinates_async(5.5, 20.0));
        REQUIRE_NOTHROW(driver->abort_slew());
        const int at_abort_return = st->goto_count.load();
        // Real time: the fake mount and the test's own polling run on the host clock, not the driver's task clock.
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
        INFO("iteration " << i << ", GOTO count at abort return=" << at_abort_return);
        CHECK(st->goto_count.load() == at_abort_return);
    }
    driver->set_connected(false);
}

TEST_CASE("SynScan AbortSlew - a stop failure still reaps the cancelled slew task",
          "[synscan][telescope][async][abort]") {
    auto st = make_handset();
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::synscan::create_synscan_telescope(
        0, endpoint(server.port()), alpacacore::vendor::synscan::SynScanVersion::V4);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    REQUIRE(server.drop_connections());
    require_alpaca_error([&] { driver->abort_slew(); }, alpacacore::AlpacaError::DriverException);

    REQUIRE_NOTHROW(driver->set_connected(false));
    REQUIRE_NOTHROW(driver->set_connected(true));
    const int before = st->goto_count.load();
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(5.5, 20.0));
    CHECK(wait_until([&] { return st->goto_count.load() > before; }, 5s));
    driver->set_connected(false);
}

TEST_CASE("SynScan AbortSlew - a failed tracking restore still clears Slewing (#830)",
          "[synscan][telescope][async][abort]") {
    auto st = make_handset();
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::synscan::create_synscan_telescope(
        0, endpoint(server.port()), alpacacore::vendor::synscan::SynScanVersion::V4);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    REQUIRE_NOTHROW(driver->set_tracking(true));
    REQUIRE_NOTHROW(driver->move_axis(0, 1.0));
    REQUIRE(driver->get_slewing());

    st->reject_tracking.store(true);
    // The stop check sends the restore after AbortSlew returns (#4196), so its failure shows in Tracking.
    REQUIRE_NOTHROW(driver->abort_slew());
    CHECK(wait_until([&] { return !driver->get_tracking(); }, 10s));
    st->reject_tracking.store(false);
    // The stop is verified on the slew slot after AbortSlew returns (#3202): Slewing clears once it is.
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
    while (driver->get_slewing() && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    CHECK(driver->get_slewing() == false);
    driver->set_connected(false);
}

TEST_CASE("SynScan async - MoveAxis supersedes a pending async slew", "[synscan][telescope][async][ownership]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::synscan::create_synscan_telescope_with_site(
        0, endpoint(server.port()), alpacacore::vendor::synscan::SynScanVersion::V4, std::nullopt, std::nullopt,
        std::nullopt, std::nullopt, alpacacore::vendor::synscan::SynScanAlignmentSetting::Auto, clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));

    driver->slew_to_coordinates_async(5.5, 20.0);
    driver->move_axis(0, 0.0);
    // Virtual time for the superseded slew task to wind down.
    clock.advance(std::chrono::milliseconds(100));
    clock.wait_for_woken_settled(std::chrono::seconds(2));
    const auto settled = st->command_snapshot();
    const int goto_index = last_goto_index(settled);
    const int stop_index = [&] {
        for (std::size_t i = 0; i < settled.size(); ++i) {
            if (is_variable_rate_command(settled[i], 16) && is_zero_rate_command(settled[i])) {
                return static_cast<int>(i);
            }
        }
        return -1;
    }();
    REQUIRE(stop_index >= 0);
    CHECK((goto_index == -1 || goto_index < stop_index));
    CHECK_FALSE(driver->get_slewing());
    driver->set_connected(false);
}

TEST_CASE("SynScan async - blocking slew replaces a pending async target", "[synscan][telescope][async][ownership]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::synscan::create_synscan_telescope_with_site(
        0, endpoint(server.port()), alpacacore::vendor::synscan::SynScanVersion::V4, std::nullopt, std::nullopt,
        std::nullopt, std::nullopt, alpacacore::vendor::synscan::SynScanAlignmentSetting::Auto, clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));

    driver->slew_to_coordinates_async(5.5, 20.0);
    alpacacore::test::call_stepping(clock, [&] { driver->slew_to_coordinates(6.0, 22.0); });
    auto commands = st->command_snapshot();
    int final_goto = last_goto_index(commands);
    REQUIRE(final_goto >= 0);
    const std::string replacement = commands[static_cast<std::size_t>(final_goto)];
    CHECK(replacement.find(',') != std::string::npos);
    // Virtual time for any stray tail of the replaced task.
    clock.advance(std::chrono::milliseconds(100));
    clock.wait_for_woken_settled(std::chrono::seconds(2));
    commands = st->command_snapshot();
    final_goto = last_goto_index(commands);
    REQUIRE(final_goto >= 0);
    CHECK(commands[static_cast<std::size_t>(final_goto)] == replacement);
    CHECK_FALSE(driver->get_slewing());
    driver->set_connected(false);
}

TEST_CASE("SynScan PulseGuide - cross-axis pulses keep the RA tracking restore", "[synscan][telescope][pulseguiding]") {
    auto st = make_handset();
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::synscan::create_synscan_telescope(
        0, endpoint(server.port()), alpacacore::vendor::synscan::SynScanVersion::V4);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    driver->set_tracking(true);

    const auto started = std::chrono::steady_clock::now();
    driver->pulse_guide(2, 1500);  // East, RA
    driver->pulse_guide(0, 300);   // North, Dec; must not cancel the RA timer
    REQUIRE(wait_until([&] { return !driver->get_is_pulse_guiding(); }, 5s));
    // The RA pulse ran its whole 1.5 s: a cancelled timer would also end it with T, but early.
    CHECK(std::chrono::steady_clock::now() - started >= std::chrono::milliseconds(1500));

    const auto commands = st->command_snapshot();
    int last_ra = -1;
    bool tracking_restored_after_ra_stop = false;
    for (std::size_t i = 0; i < commands.size(); ++i) {
        if (is_variable_rate_command(commands[i], 16)) {
            last_ra = static_cast<int>(i);
            tracking_restored_after_ra_stop = false;
        } else if (last_ra >= 0 && commands[i][0] == 'T') {
            tracking_restored_after_ra_stop = true;
        }
    }
    REQUIRE(last_ra >= 0);
    // An RA move replaces tracking on the handset and ends with the tracking command, not a stop (#1030).
    CHECK_FALSE(is_zero_rate_command(commands[static_cast<std::size_t>(last_ra)]));
    CHECK(tracking_restored_after_ra_stop);
    CHECK(driver->get_tracking());
    driver->set_connected(false);
}

TEST_CASE("SynScan PulseGuide - short Dec pulse keeps the position override of a long RA pulse (#990)",
          "[synscan][telescope][pulseguiding]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));

    // The fake mount never moves, so any difference from this reading is the private estimate.
    const double live_ra = driver->get_right_ascension();
    driver->pulse_guide(2, 1500);                        // East, RA: the estimate is held until about 5.5 s
    driver->pulse_guide(0, 100);                         // North, Dec: its own hold would end at about 4.1 s
    clock.wait_for_waiters(2, std::chrono::seconds(5));  // both pulse timers are parked
    clock.advance(std::chrono::milliseconds(4500));
    clock.wait_for_woken_settled(std::chrono::seconds(2));
    // Past the Dec pulse's hold, inside the RA pulse's: the RA estimate must still be served.
    CHECK(std::abs(driver->get_right_ascension() - live_ra) > 1e-6);
    driver->set_connected(false);
}

// The estimate a pulse leaves is served for Declination as it is for RightAscension.
TEST_CASE("SynScan PulseGuide - a Dec pulse serves its own declination estimate while it is held",
          "[synscan][telescope][pulseguiding]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));

    // The fake mount never moves, so any difference from this reading is the private estimate.
    const double live_dec = driver->get_declination();
    driver->pulse_guide(0, 1500);  // North, Dec
    REQUIRE(driver->get_is_pulse_guiding());
    CHECK(std::abs(driver->get_declination() - live_dec) > 1e-6);
    driver->set_connected(false);
}

TEST_CASE("SynScan PulseGuide - guide position does not publish as target", "[synscan][telescope][pulseguiding]") {
    auto st = make_handset();
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::synscan::create_synscan_telescope(
        0, endpoint(server.port()), alpacacore::vendor::synscan::SynScanVersion::V4);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));

    driver->pulse_guide(0, 150);
    require_alpaca_error([&] { (void)driver->get_target_right_ascension(); },
                         alpacacore::AlpacaError::InvalidOperation);
    require_alpaca_error([&] { (void)driver->get_target_declination(); }, alpacacore::AlpacaError::InvalidOperation);
    driver->set_target_right_ascension(5.5);
    driver->set_target_declination(20.0);
    driver->pulse_guide(1, 150);
    CHECK(driver->get_target_right_ascension() == 5.5);
    CHECK(driver->get_target_declination() == 20.0);
    driver->set_connected(false);
}

TEST_CASE("SynScan async slew - position reports mount feedback after PulseGuide", "[synscan][telescope][async]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    st->land_on_goto.store(false);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));

    const double position_before_pulse_ra = driver->get_right_ascension();
    const double position_before_pulse_dec = driver->get_declination();
    driver->pulse_guide(0, 1000);  // Establish a distinct private guide-position estimate.
    REQUIRE(driver->get_is_pulse_guiding());

    constexpr double target_ra = 6.0;
    constexpr double target_dec = 22.0;
    const bool position_is_distinct =
        std::abs(position_before_pulse_ra - target_ra) > 0.1 || std::abs(position_before_pulse_dec - target_dec) > 1.0;
    REQUIRE(position_is_distinct);
    driver->slew_to_coordinates_async(target_ra, target_dec);
    REQUIRE(wait_until([&] { return st->goto_count.load() > 0; }, 5s));
    // The mount never moves, so the slew ends with the far-miss failure and no repeat GOTO (#2763).
    REQUIRE(advance_until(clock, [&] { return read_slewing(*driver) != SlewingRead::True; }));

    // The fake mount acknowledges the GOTO but stays at its fixed position.
    // Completion must not make the requested target masquerade as readback.
    CHECK(std::abs(driver->get_right_ascension() - position_before_pulse_ra) < 1e-6);
    CHECK(std::abs(driver->get_declination() - position_before_pulse_dec) < 1e-6);
    driver->set_connected(false);
}

TEST_CASE("SynScan - get_link_fault does not wait on a connect holding the driver mutex",
          "[synscan][telescope][link]") {
    // The echo passes, then the handset goes silent: every later handshake query burns its
    // response timeout while set_connected(true) holds the coarse mutex_. The management
    // listing polls get_link_fault() and must not queue behind that.
    alpacacore::test::FakeMountServer server([](const std::string& chunk) -> std::string {
        if (!chunk.empty() && chunk[0] == 'K') {
            return std::string(1, chunk.size() > 1 ? chunk[1] : 'K') + "#";
        }
        return "";
    });
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::synscan::create_synscan_telescope(
        0, endpoint(server.port()), alpacacore::vendor::synscan::SynScanVersion::V4);
    driver->connect();
    // Real time: the fake mount and the test's own polling run on the host clock, not the driver's task clock.
    std::this_thread::sleep_for(std::chrono::milliseconds(300));  // inside the handshake
    REQUIRE(driver->get_connecting());
    const auto t0 = std::chrono::steady_clock::now();
    std::string fault;
    std::thread reader([&] { fault = driver->get_link_fault(); });
    reader.join();
    for (const auto& read : std::vector<std::function<void()>>{[&] { (void)driver->get_right_ascension_rate(); },
                                                               [&] { (void)driver->get_declination_rate(); },
                                                               [&] { (void)driver->get_tracking_rate(); }}) {
        try {
            read();
        } catch (const alpacacore::AlpacaException& e) {
            CHECK(e.error_code() == alpacacore::AlpacaError::NotConnected);
        }
    }
    const auto ms =
        std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - t0).count();
    // Well under the multi-second handshake timeout a lock wait would cost,
    // with headroom for the sanitizer builds on a loaded runner.
    CHECK(ms < 1000);
    CHECK(fault.empty());
    REQUIRE(wait_until([&] { return !driver->get_connecting(); }, 30s));
}

TEST_CASE("SynScan pulse state refuses a latched link fault without I/O and recovers",
          "[synscan][telescope][link][pulseguiding]") {
    const bool guiding = GENERATE(false, true);
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    using alpacacore::vendor::synscan::poll_status_now_for_testing;
    REQUIRE_NOTHROW(driver->set_tracking(true));
    if (guiding) REQUIRE_NOTHROW(driver->pulse_guide(0, 25000));
    REQUIRE(driver->get_is_pulse_guiding() == guiding);
    const double altitude = driver->get_altitude();
    // The connect started the status poll, whose first tick is still queued behind the test's exchanges on the
    // wrapper mutex (not FIFO): unpaused, it can read after the third failure below and count a fourth, or
    // after the unmute and clear the latch (nightly run 40958614341). Pausing joins it.
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);
    st->silent.store(true);
    for (int i = 0; i < 3; ++i) {
        poll_status_now_for_testing(*driver);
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
        CHECK(std::string(e.what()) == "SynScan mount communications compromised: " + fault);
    }
    CHECK(st->requests.load() == requests);
    st->silent.store(false);
    poll_status_now_for_testing(*driver);
    CHECK(driver->get_altitude() == altitude);
    CHECK(driver->get_link_fault().empty());
    CHECK(driver->get_is_pulse_guiding() == guiding);
    driver->abort_slew();
    CHECK_FALSE(driver->get_is_pulse_guiding());
    driver->set_connected(false);
}

TEST_CASE("SynScan commanded state refuses a latched fault while safety stops still reach the handset",
          "[synscan][telescope][link]") {
    const bool moving = GENERATE(false, true);
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    using alpacacore::vendor::synscan::poll_status_now_for_testing;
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
    // The connect started the status poll, whose first tick is still queued behind the test's exchanges on the
    // wrapper mutex (not FIFO): unpaused, it can read after the third failure below and count a fourth, or
    // after the unmute and clear the latch (nightly run 40958614341). Pausing joins it.
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);
    st->silent.store(true);
    for (int i = 0; i < 3; ++i) {
        poll_status_now_for_testing(*driver);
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
            CHECK(std::string(e.what()) == "SynScan mount communications compromised: " + fault);
        }
    }
    CHECK(st->requests.load() == requests);
    CHECK(driver->get_connected());
    CHECK(driver->get_can_pulse_guide());
    CHECK_FALSE(driver->get_name().empty());
    for (const auto& value : driver->get_device_state()) {
        CHECK(value.name == "TimeStamp");
    }
    st->silent.store(false);  // replies work again, but no poll has cleared the latch
    const int before_stop = st->command_count('P');
    REQUIRE_NOTHROW(driver->move_axis(1, 0.0));
    CHECK(st->command_count('P') > before_stop);
    const int before_abort = st->command_count('P');
    REQUIRE_NOTHROW(driver->abort_slew());
    CHECK(st->command_count('P') > before_abort);
    CHECK(driver->get_link_fault() == fault);
    poll_status_now_for_testing(*driver);
    CHECK(driver->get_link_fault().empty());
    for (const auto& [name, read] : reads) {
        INFO(name);
        CHECK_NOTHROW(read());
    }
    driver->set_connected(false);
}

TEST_CASE("SynScan position - stale cache faults after repeated failed polls and recovers",
          "[synscan][telescope][link]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::synscan::create_synscan_telescope_with_site(
        0, endpoint(server.port()), alpacacore::vendor::synscan::SynScanVersion::V4, std::nullopt, std::nullopt,
        std::nullopt, std::nullopt, alpacacore::vendor::synscan::SynScanAlignmentSetting::Auto, clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    using alpacacore::vendor::synscan::poll_status_now_for_testing;
    const double ra = driver->get_right_ascension();
    st->silent.store(true);

    // One failed tick: the frame ages but is still served; a single lost reply is not a fault.
    poll_status_now_for_testing(*driver);
    CHECK(std::abs(driver->get_right_ascension() - ra) < 1e-6);
    CHECK(driver->get_link_fault().empty());

    // The third consecutive failed tick latches the fault: the stale frame is no longer an answer.
    poll_status_now_for_testing(*driver);
    poll_status_now_for_testing(*driver);
    std::string last_error;
    try {
        (void)driver->get_right_ascension();
        FAIL("stale position must not be served after a latched link fault");
    } catch (const alpacacore::AlpacaException& e) {
        CHECK(e.error_code() == alpacacore::AlpacaError::DriverException);
        last_error = e.what();
    }
    CHECK(driver->get_connected());
    CHECK(last_error.find("communications compromised") != std::string::npos);
    CHECK_FALSE(driver->get_link_fault().empty());  // surfaced to the management listing

    // The faulted frame is not served for Alt/Az either.
    try {
        (void)driver->get_altitude();
        FAIL("a faulted frame must not be served for Alt/Az");
    } catch (const alpacacore::AlpacaException& e) {
        CHECK(e.error_code() == alpacacore::AlpacaError::DriverException);
    }

    // Recovery is automatic: the next answered tick clears the latch.
    st->silent.store(false);
    poll_status_now_for_testing(*driver);
    CHECK(std::abs(driver->get_right_ascension() - ra) < 1e-6);
    CHECK(driver->get_link_fault().empty());
    st->silent.store(false);
    driver->set_connected(false);
}

// SynScan "T" modes (protocol v3.3): 1 = Alt/Az, 2 = equatorial in either hemisphere, 3 = PEC. The handset applies
// its own site, so a southern site must still send 2; 3 would start PEC playback.
TEST_CASE("SynScan tracking - mode follows mount geometry, the same in either hemisphere",
          "[synscan][telescope][tracking]") {
    using alpacacore::vendor::synscan::SynScanAlignmentSetting;
    struct Expected {
        unsigned char model_id;
        SynScanAlignmentSetting setting;
        alpacacore::AlignmentMode alignment;
        bool south;
        unsigned char tracking_mode;
    };
    for (const auto& expected :
         {Expected{50, SynScanAlignmentSetting::Auto, alpacacore::AlignmentMode::GermanPolar, false, 2},
          Expected{50, SynScanAlignmentSetting::Auto, alpacacore::AlignmentMode::GermanPolar, true, 2},
          Expected{128, SynScanAlignmentSetting::Auto, alpacacore::AlignmentMode::AltAz, false, 1},
          Expected{128, SynScanAlignmentSetting::Auto, alpacacore::AlignmentMode::AltAz, true, 1},
          Expected{159, SynScanAlignmentSetting::Auto, alpacacore::AlignmentMode::AltAz, false, 1},
          // #860: the configured geometry decides for an AZ-EQ mount (5 = AZ-EQ6, 6 = AZ-EQ5) ...
          Expected{5, SynScanAlignmentSetting::Equatorial, alpacacore::AlignmentMode::GermanPolar, false, 2},
          Expected{6, SynScanAlignmentSetting::Equatorial, alpacacore::AlignmentMode::GermanPolar, true, 2},
          Expected{5, SynScanAlignmentSetting::AltAz, alpacacore::AlignmentMode::AltAz, false, 1},
          // ... and is ignored for a mount whose geometry the model ID fixes.
          Expected{50, SynScanAlignmentSetting::AltAz, alpacacore::AlignmentMode::GermanPolar, false, 2},
          Expected{128, SynScanAlignmentSetting::Equatorial, alpacacore::AlignmentMode::AltAz, false, 1}}) {
        auto st = make_handset();
        st->model_id.store(expected.model_id);
        alpacacore::test::FakeMountServer server(st->responder());
        REQUIRE(server.ok());
        auto driver = alpacacore::vendor::synscan::create_synscan_telescope_with_site(
            0, endpoint(server.port()), alpacacore::vendor::synscan::SynScanVersion::V4, std::nullopt, std::nullopt,
            std::nullopt, std::nullopt, expected.setting);
        REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
        driver->set_site_latitude(expected.south ? -41.3 : 41.3);
        driver->set_site_longitude(174.8);
        CHECK(driver->get_alignment_mode() == expected.alignment);
        driver->set_tracking(true);

        const auto commands = st->command_snapshot();
        const auto tracking = std::find_if(commands.rbegin(), commands.rend(), [](const std::string& command) {
            return command.size() >= 2 && command[0] == 'T';
        });
        REQUIRE(tracking != commands.rend());
        CHECK(static_cast<unsigned char>((*tracking)[1]) == expected.tracking_mode);
        driver->set_connected(false);
    }

    auto st = make_handset();
    st->model_id.store(5);  // AZ-EQ can be used in two alignment configurations; the HC does not report which.
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    // alignmentMode "auto" (or absent) keeps the refusal to guess (#857).
    auto driver = alpacacore::vendor::synscan::create_synscan_telescope(
        0, endpoint(server.port()), alpacacore::vendor::synscan::SynScanVersion::V4);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    require_alpaca_error([&] { (void)driver->get_alignment_mode(); }, alpacacore::AlpacaError::DriverException);
    require_alpaca_error([&] { driver->set_tracking(true); }, alpacacore::AlpacaError::DriverException);
    CHECK(st->command_count('T') == 0);
    driver->set_connected(false);
}

TEST_CASE("SynScan PulseGuide - a same-axis replacement runs for its requested duration",
          "[synscan][telescope][pulseguiding]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::synscan::create_synscan_telescope_with_site(
        0, endpoint(server.port()), alpacacore::vendor::synscan::SynScanVersion::V4, std::nullopt, std::nullopt,
        std::nullopt, std::nullopt, alpacacore::vendor::synscan::SynScanAlignmentSetting::Auto, clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));

    driver->pulse_guide(0, 2000);
    driver->pulse_guide(0, 2000);
    // Virtual time for the replaced pulse task to wind down; the 2 s pulse is still running.
    clock.advance(std::chrono::milliseconds(300));
    clock.wait_for_woken_settled(std::chrono::seconds(2));

    const auto commands = st->command_snapshot();
    int last_dec = -1;
    for (std::size_t i = 0; i < commands.size(); ++i) {
        if (is_variable_rate_command(commands[i], 17)) {
            last_dec = static_cast<int>(i);
        }
    }
    REQUIRE(last_dec >= 0);
    CHECK_FALSE(is_zero_rate_command(commands[static_cast<std::size_t>(last_dec)]));
    CHECK(driver->get_is_pulse_guiding());
    driver->set_connected(false);
}

TEST_CASE("SynScan AbortSlew - stops active pulse tasks and restores requested tracking",
          "[synscan][telescope][pulseguiding][abort]") {
    for (const int direction : {0, 2}) {
        alpacacore::test::FakeTaskClock clock;
        auto st = make_handset();
        // The log size below spans a status-poll tick; the poll's own reads (e, t) are not what the case pins.
        st->log_status_reads.store(false);
        alpacacore::test::FakeMountServer server(st->responder());
        REQUIRE(server.ok());
        auto driver = alpacacore::vendor::synscan::create_synscan_telescope_with_site(
            0, endpoint(server.port()), alpacacore::vendor::synscan::SynScanVersion::V4, std::nullopt, std::nullopt,
            std::nullopt, std::nullopt, alpacacore::vendor::synscan::SynScanAlignmentSetting::Auto, clock);
        REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
        driver->set_tracking(true);
        const int tracking_before = st->command_count('T');
        driver->pulse_guide(direction, 1500);
        REQUIRE(driver->get_is_pulse_guiding());
        REQUIRE_NOTHROW(driver->abort_slew());
        const auto at_abort = st->command_snapshot();
        const int at_abort_size = static_cast<int>(at_abort.size());
        CHECK_FALSE(driver->get_is_pulse_guiding());
        if (direction == 2) {
            CHECK(st->command_count('T') == tracking_before + 1);
            CHECK(driver->get_tracking());
        }
        clock.advance(std::chrono::milliseconds(1700));
        CHECK(clock.wait_for_woken_settled(std::chrono::seconds(2)));
        CHECK(static_cast<int>(st->command_snapshot().size()) == at_abort_size);
        driver->set_connected(false);
    }
}

TEST_CASE("SynScan AbortSlew - does not restore tracking disabled during an RA pulse",
          "[synscan][telescope][pulseguiding][abort]") {
    auto st = make_handset();
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::synscan::create_synscan_telescope(
        0, endpoint(server.port()), alpacacore::vendor::synscan::SynScanVersion::V4);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    driver->set_tracking(true);
    driver->pulse_guide(2, 1500);
    driver->set_tracking(false);
    const int tracking_writes_before_abort = st->command_count('T');
    REQUIRE_NOTHROW(driver->abort_slew());
    CHECK_FALSE(driver->get_tracking());
    CHECK(st->command_count('T') == tracking_writes_before_abort);
    driver->set_connected(false);
}

TEST_CASE("SynScan PulseGuide - SlewToCoordinates reaps the pulse and clears IsPulseGuiding (#831)",
          "[synscan][telescope][pulseguiding][reap]") {
    enum class Op { SlewToCoordinates, SlewToCoordinatesAsync, Park };
    for (const Op op : {Op::SlewToCoordinates, Op::SlewToCoordinatesAsync, Op::Park}) {
        alpacacore::test::FakeTaskClock clock;
        auto st = make_handset(clock);
        alpacacore::test::FakeMountServer server(st->responder());
        REQUIRE(server.ok());
        auto driver = make_driver(server.port(), clock);
        REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));

        driver->pulse_guide(0, 60000);  // outlasts the sync slew, so only the reap can clear it
        REQUIRE(driver->get_is_pulse_guiding());
        switch (op) {
            case Op::SlewToCoordinates:
                run_virtual(
                    clock, [&] { driver->slew_to_coordinates(5.5, 20.0); },
                    [&] { return st->goto_count.load() >= 1; });  // the pulse is reaped, the GOTO is out
                break;
            case Op::SlewToCoordinatesAsync:
                driver->slew_to_coordinates_async(5.5, 20.0);
                break;
            case Op::Park:
                driver->park();
                break;
        }
        INFO("op " << static_cast<int>(op));
        CHECK_FALSE(driver->get_is_pulse_guiding());
        // The async slew and the park run on the task clock: step them out before the disconnect joins them.
        REQUIRE(advance_until(clock, [&] { return !driver->get_slewing(); }));
        driver->set_connected(false);
    }
}

// A reaper stores a cancel flag and then wakes the parked task. If the notify
// does not pass through task_mutex_, a task that has read its flag as false
// but not yet blocked misses it and sleeps until the next advance(), holding
// up the reaper's join. FakeTaskClock's before_block hook holds the first
// parked task in that window until its predicate sees the reaper's store;
// with notify_task_waiters() the reaper is then blocked on task_mutex_ until
// the task blocks, without it the notify goes by while the task is outside
// its wait and the join hangs (same shape as the Sky-Watcher case, #743).
TEST_CASE("SynScan async - a reaper's cancel is not lost between a parked task's check and its block",
          "[synscan][telescope][async][pulseguiding]") {
    std::atomic<bool> at_window{false};
    std::atomic<int> fired{0};
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::synscan::create_synscan_telescope_with_site(
        0, endpoint(server.port()), alpacacore::vendor::synscan::SynScanVersion::V4, std::nullopt, std::nullopt,
        std::nullopt, std::nullopt, alpacacore::vendor::synscan::SynScanAlignmentSetting::Auto, clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));

    // Only the status poll is parked on the clock: it registered before the hook is set and its own generation
    // never moves during the case, so it stays blocked past the hook and the pulse task below is the first thread
    // at the hook.
    REQUIRE(clock.wait_for_waiters(1, std::chrono::milliseconds(5000)));
    REQUIRE(clock.waiter_count() == 1);
    clock.set_before_block([&](const std::function<bool()>& pred) {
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
    driver->pulse_guide(0, 2000);  // North: its timer parks on the clock
    REQUIRE(wait_until([&] { return at_window.load(); }, 3s));

    // The superseding pulse reaps the parked one: cancel, notify, join.
    std::atomic<bool> reaped{false};
    std::thread reaper([&] {
        driver->pulse_guide(0, 300);
        reaped.store(true);
    });
    CHECK(wait_until([&] { return reaped.load(); }, 2s));

    // Whatever happened, reaching the timer's deadline wakes it, so the case ends instead of hanging in a join.
    clock.advance(std::chrono::seconds(5));
    reaper.join();
    driver->set_connected(false);
    driver.reset();
    clock.set_before_block(nullptr);
}

// Decision 0022 rules 2 and 3 (#3330): the 8 s Slewing hold is a util::HoldWindow armed when a GOTO starts, and the
// landing is the handset's own stopped status, never the window. A GOTO the handset reports for 1.5 s reads Slewing
// false before the 8 s hold ends, and the landing cleared the window, so a PulseGuide right after is not refused.
TEST_CASE("SynScan hold window - a GOTO the handset reports done lands before the 8 s hold ends (#3330)",
          "[synscan][telescope][hold-window]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    std::atomic<std::thread::id> worker{};
    std::atomic<bool> finished{false};
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    driver->set_tracking(true);
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);

    alpacacore::vendor::synscan::seams_for_testing(*driver).slew_spawn.set([&](std::function<void()> body) {
        return std::thread([&, body = std::move(body)] {
            worker = std::this_thread::get_id();
            body();
            finished = true;
        });
    });
    // The paused poll also waits on the clock. Advance for the GOTO itself, allowing its socket reads to finish.
    const auto step_slew = [&] {
        if (finished.load() || clock.wait_for_waiter_thread(worker.load(), 10ms)) {
            clock.advance(250ms);
            clock.wait_for_woken_settled(2s);
        }
    };
    const auto start = clock.now();
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(5.5, 20.0));
    REQUIRE(wait_until([&] { return st->goto_count.load() > 0; }, 5s));
    REQUIRE(wait_until(
        [&] {
            step_slew();
            return !driver->get_slewing();
        },
        10s));
    CHECK(clock.now() - start < std::chrono::seconds(8));
    REQUIRE_NOTHROW(driver->pulse_guide(0, 500));  // North
    CHECK(driver->get_is_pulse_guiding());
    driver->set_connected(false);
}

// Decision 0022 rule 3 (#3330): a stopped status the handset sends before it ever reported the GOTO is not a landing
// for 8 s after the GOTO went out (no rig run has shown how soon `L` reports a GOTO). The mount already sits on the
// target, so the 2 s start check passes and only that guard keeps Slewing true.
TEST_CASE("SynScan hold window - a GOTO the handset never reports keeps Slewing for 8 s on a mount at its target",
          "[synscan][telescope][hold-window]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    st->no_motion.store(true);
    st->land_on_goto.store(false);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    std::atomic<std::thread::id> worker{};
    std::atomic<bool> finished{false};
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    driver->set_tracking(true);
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);

    alpacacore::vendor::synscan::seams_for_testing(*driver).slew_spawn.set([&](std::function<void()> body) {
        return std::thread([&, body = std::move(body)] {
            worker = std::this_thread::get_id();
            body();
            finished = true;
        });
    });
    const auto step_slew = [&] {
        if (finished.load() || clock.wait_for_waiter_thread(worker.load(), 10ms)) {
            clock.advance(250ms);
            clock.wait_for_woken_settled(2s);
        }
    };
    // The handset's position, "12AB0500,20000500#".
    const double ra = 0x12AB0500 / 4294967296.0 * 24.0;
    const double dec = 0x20000500 / 4294967296.0 * 360.0;
    const auto start = clock.now();
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(ra, dec));
    REQUIRE(wait_until([&] { return st->goto_count.load() > 0; }, 5s));
    REQUIRE(wait_until(
        [&] {
            step_slew();
            return clock.now() - start >= 7750ms;
        },
        10s));
    CHECK(driver->get_slewing());
    REQUIRE(wait_until(
        [&] {
            step_slew();
            return read_slewing(*driver) != SlewingRead::True;
        },
        10s));
    CHECK(read_slewing(*driver) == SlewingRead::False);  // landed on target, no error
    CHECK(clock.now() - start >= std::chrono::seconds(8));
    driver->set_connected(false);
}

// A dropped `L` reply is not the handset reporting the GOTO (#3330): the read fails, the wait keeps its cached
// Slewing, and the next stopped `L` is still before the handset ever reported the GOTO, so it is no landing for 8 s.
TEST_CASE("SynScan hold window - a dropped first status reply does not count as the handset reporting the GOTO",
          "[synscan][telescope][hold-window]") {
    alpacacore::test::FakeTaskClock clock;
    std::atomic<bool> dropped{false};  // the fake calls a copy of the hook, so the flag lives here
    auto st = make_handset(clock);
    st->no_motion.store(true);
    st->land_on_goto.store(false);
    {
        std::lock_guard<std::mutex> lock(st->before_reply_mutex);
        st->before_reply = [state = st.get(), &dropped](const std::string& command) {
            if (command != "L" || !state->goto_seen.load() || dropped.exchange(true)) return;
            state->drop_slew_status = 1;  // the first L after the GOTO goes unanswered
        };
    }
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    std::atomic<std::thread::id> worker{};
    std::atomic<bool> finished{false};
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    driver->set_tracking(true);
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);

    alpacacore::vendor::synscan::seams_for_testing(*driver).slew_spawn.set([&](std::function<void()> body) {
        return std::thread([&, body = std::move(body)] {
            worker = std::this_thread::get_id();
            body();
            finished = true;
        });
    });
    const auto step_slew = [&] {
        if (finished.load() || clock.wait_for_waiter_thread(worker.load(), 10ms)) {
            clock.advance(250ms);
            clock.wait_for_woken_settled(2s);
        }
    };
    // The handset's position, "12AB0500,20000500#".
    const double ra = 0x12AB0500 / 4294967296.0 * 24.0;
    const double dec = 0x20000500 / 4294967296.0 * 360.0;
    const auto start = clock.now();
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(ra, dec));
    REQUIRE(wait_until([&] { return st->goto_count.load() > 0; }, 5s));
    REQUIRE(wait_until(
        [&] {
            step_slew();
            return finished.load() || clock.now() - start >= 7750ms;
        },
        10s));
    CHECK(st->drop_slew_status.load() == 0);  // the drop was consumed
    CHECK(driver->get_slewing());
    REQUIRE(wait_until(
        [&] {
            step_slew();
            return read_slewing(*driver) != SlewingRead::True;
        },
        10s));
    CHECK(read_slewing(*driver) == SlewingRead::False);
    CHECK(clock.now() - start >= std::chrono::seconds(8));
    driver->set_connected(false);
}

// Rule 2: AbortSlew clears the hold, so Slewing reads false as soon as it returns.
TEST_CASE("SynScan hold window - AbortSlew inside the hold clears Slewing at once",
          "[synscan][telescope][hold-window]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    driver->set_tracking(true);
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);

    const auto start = clock.now();
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(5.5, 20.0));
    REQUIRE(wait_until([&] { return st->goto_count.load() > 0; }, 5s));
    REQUIRE(advance_until(clock, [&] { return clock.now() - start >= std::chrono::seconds(2); }));
    REQUIRE(driver->get_slewing());
    // The stop is verified on the task clock (#2412).
    REQUIRE_NOTHROW(alpacacore::test::abort_slew_stepping(clock, *driver));
    CHECK_FALSE(driver->get_slewing());
    driver->set_connected(false);
}

// Rule 4: IsPulseGuiding is a per-axis util::HoldWindow on the task clock, the pulse plus the 1 s completion delay.
TEST_CASE("SynScan hold window - a pulse keeps its axis while virtual time has not reached its end",
          "[synscan][telescope][hold-window][pulseguiding]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);

    driver->pulse_guide(0, 500);  // North: Dec, 0.5 s, held until 1.5 s
    REQUIRE(driver->get_is_pulse_guiding());
    clock.advance(std::chrono::milliseconds(500));  // the pulse body sends its stop
    REQUIRE(clock.wait_for_woken_settled(std::chrono::seconds(2)));
    clock.advance(std::chrono::milliseconds(999));
    REQUIRE(clock.wait_for_woken_settled(std::chrono::seconds(2)));
    CHECK(driver->get_is_pulse_guiding());
    clock.advance(std::chrono::milliseconds(1));  // exact to the tick
    CHECK_FALSE(driver->get_is_pulse_guiding());
    driver->set_connected(false);
}

// Rule 2 (#1836): the pulse window is armed before the rate command goes out, so a client polling IsPulseGuiding while
// the command is on the wire already reads true. The fake reads the getter when the Dec rate command reaches it.
TEST_CASE("SynScan hold window - the pulse window is armed before the guide rate command is written",
          "[synscan][telescope][hold-window][pulseguiding]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    std::atomic<alpacacore::TelescopeDriver*> watched{nullptr};
    std::atomic<int> guiding_at_command{-1};  // -1: no Dec rate command seen yet
    alpacacore::test::FakeMountServer server(
        [&watched, &guiding_at_command, inner = st->responder()](const std::string& chunk) {
            alpacacore::TelescopeDriver* const driver = watched.load();
            if (driver != nullptr && is_variable_rate_command(chunk, 17) && !is_zero_rate_command(chunk) &&
                guiding_at_command.load() < 0) {
                try {
                    guiding_at_command.store(driver->get_is_pulse_guiding() ? 1 : 0);
                } catch (...) {
                    guiding_at_command.store(2);
                }
            }
            return inner(chunk);
        });
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);
    watched.store(driver.get());

    driver->pulse_guide(0, 500);  // North: Dec
    watched.store(nullptr);
    CHECK(guiding_at_command.load() == 1);
    CHECK(driver->get_is_pulse_guiding());
    driver->set_connected(false);
}

// Rule 2 (#1836): a rate command that fails clears the window it armed, so IsPulseGuiding reads false at once, not for
// the pulse plus the 1 s completion delay. Over TCP a send on a reset connection is a lost link at once (decision 0009
// rule 2a, #2718), so the window is checked through the lost link: IsPulseGuiding answers NotConnected. An earlier RA
// stop whose tracking restore timed out leaves the cached mode owed to the handset, so the pulse reads no `t` and the
// rate command is its first exchange after the slewing gate's `L`.
TEST_CASE("SynScan hold window - a pulse rate command on a reset connection answers NotConnected",
          "[synscan][telescope][hold-window][pulseguiding]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock, 300);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    driver->set_tracking(true);
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);

    st->reject_tracking.store(true);
    REQUIRE_THROWS(driver->move_axis(0, 0.0));  // the stop lands, its tracking restore times out
    st->reject_tracking.store(false);
    REQUIRE(server.drop_connections());

    // East: RA; the rate command's write fails and the link is lost at once (decision 0009 rule 2a, #2718).
    require_alpaca_error([&] { driver->pulse_guide(2, 500); }, alpacacore::AlpacaError::NotConnected);
    CHECK_FALSE(driver->get_connected());
    require_alpaca_error([&] { static_cast<void>(driver->get_is_pulse_guiding()); },
                         alpacacore::AlpacaError::NotConnected);
    driver->set_connected(false);
}

// Rule 2 (#1836): a SlewToCoordinates whose GOTO send throws clears the 8 s window it armed, so Slewing reads false as
// soon as the call has failed (it was true for 8 s). The handset never answers the GOTO, so the send times out.
TEST_CASE("SynScan hold window - a SlewToCoordinates whose GOTO send fails leaves Slewing false",
          "[synscan][telescope][hold-window]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock, 300);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    driver->set_tracking(true);
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);

    st->reject_goto.store(true);
    REQUIRE_THROWS(driver->slew_to_coordinates(5.5, 20.0));  // no virtual time passes: the window would be open
    REQUIRE(st->goto_held.load());
    CHECK(read_slewing(*driver) == SlewingRead::False);
    driver->set_connected(false);
}

// The mode a stop restores is the one the handset held when the motion started, not the one cached at connect: a
// keypad change in between must not be undone by AbortSlew or MoveAxis(0).
namespace {
std::unique_ptr<alpacacore::TelescopeDriver> connect_with_stale_tracking(const std::shared_ptr<FakeSynScanHandset>& st,
                                                                         alpacacore::test::FakeMountServer& server) {
    auto driver = alpacacore::vendor::synscan::create_synscan_telescope(
        0, endpoint(server.port()), alpacacore::vendor::synscan::SynScanVersion::V4);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    REQUIRE(driver->get_tracking());  // fills the driver's cache with the handset's mode 1
    st->tracking_mode = 0;            // the keypad turns tracking off
    return driver;
}
}  // namespace

TEST_CASE("SynScan AbortSlew - does not turn tracking back on after a keypad change",
          "[synscan][telescope][abort][tracking]") {
    auto st = make_handset();
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = connect_with_stale_tracking(st, server);
    const int writes_before = st->command_count('T');
    REQUIRE_NOTHROW(driver->abort_slew());
    CHECK(st->command_count('T') == writes_before);
    CHECK(st->tracking_mode.load() == 0);
    CHECK_FALSE(driver->get_tracking());
    driver->set_connected(false);
}

TEST_CASE("SynScan MoveAxis - stopping RA does not turn tracking back on after a keypad change",
          "[synscan][telescope][moveaxis][tracking]") {
    auto st = make_handset();
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = connect_with_stale_tracking(st, server);
    const int writes_before = st->command_count('T');
    driver->move_axis(0, 0.5);
    driver->move_axis(0, 0.0);
    CHECK(st->command_count('T') == writes_before);
    CHECK(st->tracking_mode.load() == 0);
    driver->set_connected(false);
}

// The handset's 't' does not hold the mode while an axis settles or moves: just after the tracking restore of an RA
// stop it reads 0, and while a Dec move runs it reads 1 (rig TRACE, SynScan V4 firmware 6.04, 2026-12-05). ConformU's
// MoveAxis tracking check failed on both. The driver keeps the mode it commanded until the axes are still.
TEST_CASE("SynScan MoveAxis - an RA start right after a stop keeps the restored mode, not the settling read",
          "[synscan][telescope][moveaxis][tracking]") {
    auto st = make_handset();
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::synscan::create_synscan_telescope(
        0, endpoint(server.port()), alpacacore::vendor::synscan::SynScanVersion::V4);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    REQUIRE(driver->get_tracking());
    driver->move_axis(0, 4.0);
    driver->move_axis(0, 0.0);  // the stop restores tracking
    const int writes_after_first_stop = st->command_count('T');
    st->tracking_read_override = 0;  // the RA motor is not tracking again yet
    driver->move_axis(0, -4.0);
    driver->move_axis(0, 0.0);
    st->tracking_read_override = -1;
    CHECK(st->command_count('T') == writes_after_first_stop + 1);  // the second stop restored tracking too
    CHECK(st->tracking_mode.load() != 0);
    CHECK(driver->get_tracking());
    driver->set_connected(false);
}

TEST_CASE("SynScan MoveAxis - a Dec move and its stop do not publish the moving handset's tracking read",
          "[synscan][telescope][moveaxis][tracking]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    using alpacacore::vendor::synscan::poll_status_now_for_testing;
    driver->set_tracking(false);
    advance_for(clock, std::chrono::milliseconds(3500));  // past the settle of the tracking write
    driver->move_axis(1, 4.0);
    st->tracking_read_override = 1;  // the handset reads 1 while the Dec motor slews and settles
    poll_status_now_for_testing(*driver);
    CHECK_FALSE(driver->get_tracking());
    driver->move_axis(1, 0.0);
    poll_status_now_for_testing(*driver);
    CHECK_FALSE(driver->get_tracking());  // the read just after the stop
    advance_for(clock, std::chrono::milliseconds(3500));
    poll_status_now_for_testing(*driver);
    CHECK(driver->get_tracking());  // past the settle the handset's read stands again
    driver->set_connected(false);
}

TEST_CASE("SynScan AbortSlew - a stop does not publish the settling handset's tracking read",
          "[synscan][telescope][abort][tracking]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    using alpacacore::vendor::synscan::poll_status_now_for_testing;
    driver->set_tracking(false);  // the stop sends no tracking restore
    advance_for(clock, std::chrono::milliseconds(3500));
    driver->move_axis(1, 4.0);
    st->tracking_read_override = 1;
    const int writes_before = st->command_count('T');
    const auto verify = abort_slew_named(*driver);  // reads no tracking mode: the Dec motor still runs
    poll_status_now_for_testing(*driver);
    CHECK_FALSE(driver->get_tracking());
    // A slow stop verify: its first read comes after the settle the stops began, so it resends and ends about 4.25 s
    // in. The axes count as still from there, and the read just after is still the settling one.
    REQUIRE(clock.wait_for_waiter_thread(verify, std::chrono::seconds(20)));  // the 3.5 s lands on its first wait
    clock.advance(std::chrono::milliseconds(3500));
    clock.wait_for_woken_settled(std::chrono::seconds(2));
    REQUIRE(advance_body_until(clock, verify, [&] { return !driver->get_slewing(); }, std::chrono::milliseconds(50)));
    poll_status_now_for_testing(*driver);
    CHECK_FALSE(driver->get_tracking());
    CHECK(st->command_count('T') == writes_before);  // AbortSlew restored no mode
    driver->set_connected(false);
}

// A guide pulse is not a slew, so this AbortSlew runs no stop verify, and with Tracking switched off during the pulse
// it restores no mode: the hold starts when the stops go out.
TEST_CASE("SynScan AbortSlew - a stop of an RA pulse does not publish the settling handset's tracking read",
          "[synscan][telescope][abort][pulseguiding][tracking]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    using alpacacore::vendor::synscan::poll_status_now_for_testing;
    driver->set_tracking(true);
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);
    driver->pulse_guide(2, 9000);  // East: the RA motor
    driver->set_tracking(false);
    clock.advance(std::chrono::milliseconds(3500));  // past the settle of the tracking write
    REQUIRE(driver->get_is_pulse_guiding());
    st->tracking_read_override = 1;
    REQUIRE_NOTHROW(driver->abort_slew());
    REQUIRE_FALSE(driver->get_is_pulse_guiding());
    poll_status_now_for_testing(*driver);
    CHECK_FALSE(driver->get_tracking());
    driver->set_connected(false);
}

// A guide pulse runs its motor under the driver as a MoveAxis does: the handset's tracking read is not believed while
// the pulse's window is open, on either axis.
TEST_CASE("SynScan PulseGuide - a running pulse does not publish the handset's tracking read",
          "[synscan][telescope][pulseguiding][tracking]") {
    const int direction = GENERATE(0, 2);  // North: the Dec motor; East: the RA motor
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    using alpacacore::vendor::synscan::poll_status_now_for_testing;
    driver->set_tracking(true);
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);
    clock.advance(std::chrono::milliseconds(3500));  // past the settle of the tracking write
    driver->pulse_guide(direction, 3000);
    st->tracking_read_override = 0;  // the handset reads 0 while the motor runs
    poll_status_now_for_testing(*driver);
    CHECK(driver->get_tracking());
    st->tracking_read_override = -1;
    driver->set_connected(false);
}

// #3909: an RA pulse reads the handset's mode before it moves, so a keypad switch-off the poll has not seen refuses it.
TEST_CASE("SynScan PulseGuide - an RA pulse is refused when the keypad has just switched tracking off",
          "[synscan][telescope][pulseguiding][tracking]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    driver->set_tracking(true);
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);
    clock.advance(std::chrono::milliseconds(3500));  // past the settle of the tracking write
    st->tracking_mode.store(0);
    CHECK(driver->get_tracking());  // the last poll's
    const int rates = st->command_count('P');
    const int tracking_writes = st->command_count('T');
    require_alpaca_error([&] { driver->pulse_guide(2, 500); }, alpacacore::AlpacaError::InvalidOperation);
    CHECK(st->command_count('P') == rates);
    CHECK(st->command_count('T') == tracking_writes);
    CHECK_FALSE(driver->get_tracking());
    CHECK_FALSE(driver->get_is_pulse_guiding());
    driver->set_connected(false);
}

// A handset that never answers `t` leaves the mode unknown: no poll may publish a mode it did not read.
TEST_CASE("SynScan Tracking - a handset that never answers the tracking read leaves Tracking not known",
          "[synscan][telescope][tracking]") {
    auto st = make_handset();
    st->reject_tracking_read = true;
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::synscan::create_synscan_telescope(
        0, endpoint(server.port(), 300), alpacacore::vendor::synscan::SynScanVersion::V4);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    alpacacore::vendor::synscan::poll_status_now_for_testing(*driver);
    std::string message;
    CHECK(alpacacore::test::error_code_of([&] { (void)driver->get_tracking(); }, &message) ==
          static_cast<int>(alpacacore::AlpacaError::DriverException));
    CHECK(message.find("not known yet") != std::string::npos);
    driver->set_connected(false);
}

// A poll whose `t` read failed keeps the mode the driver holds, whether a poll read it or a Tracking write set it: no
// value is taken from a read that did not answer.
TEST_CASE("SynScan Tracking - a poll whose tracking read fails keeps the mode the driver holds",
          "[synscan][telescope][tracking]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock, 300);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    using alpacacore::vendor::synscan::poll_status_now_for_testing;
    REQUIRE(driver->get_tracking());  // read from the handset
    st->reject_tracking_read = true;
    poll_status_now_for_testing(*driver);
    CHECK(driver->get_tracking());
    driver->set_tracking(false);
    advance_for(clock, std::chrono::milliseconds(3500));  // past the settle of the tracking write
    poll_status_now_for_testing(*driver);
    CHECK_FALSE(driver->get_tracking());
    st->reject_tracking_read = false;
    driver->set_connected(false);
}

// A SynScan V4 handset (firmware 6.04) answered the first command after stopping a 4 deg/s MoveAxis 1.55 s later
// (rig TRACE, 2026-12-05). A status poll exchange caught in that time held the line, and the next MoveAxis stop waited
// 1.7 s behind it. The poll ticks every 1 s: after a stop of a moving axis it sends nothing until kStopQuietWindow.
// The handset's read is not believed while the Dec motor runs, so a Dec start reads it first: a keypad change made
// before the Dec jog is the mode the next RA stop restores.
TEST_CASE("SynScan MoveAxis - a Dec start reads the mode an RA jog during it restores",
          "[synscan][telescope][moveaxis][tracking]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    driver->move_axis(0, 0.5);
    driver->move_axis(0, 0.0);  // the driver holds a mode it read
    advance_for(clock, std::chrono::milliseconds(3500));
    st->tracking_mode = 0;  // the keypad turns tracking off
    const int writes_before = st->command_count('T');
    driver->move_axis(1, 0.5);
    driver->move_axis(0, 0.5);
    driver->move_axis(0, 0.0);
    CHECK(st->command_count('T') == writes_before);
    driver->move_axis(1, 0.0);
    driver->set_connected(false);
}

TEST_CASE("SynScan MoveAxis - the status poll stays off the line just after a stop",
          "[synscan][telescope][moveaxis][timing]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    driver->move_axis(0, 4.0);
    driver->move_axis(0, 0.0);
    const int requests = st->requests.load();
    advance_for(clock, std::chrono::milliseconds(1900));
    CHECK(st->requests.load() == requests);
    advance_for(clock, std::chrono::milliseconds(300));
    CHECK(wait_until([&] { return st->requests.load() > requests; }, 2s));
    driver->set_connected(false);
}

TEST_CASE("SynScan AbortSlew - the status poll stays off the line just after a stop of a moving mount",
          "[synscan][telescope][abort][timing]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    driver->move_axis(0, 4.0);
    const auto stopped_at = clock.now();
    REQUIRE_NOTHROW(driver->abort_slew());
    // The stop verify would read the mount through the window below. A Dec stop supersedes it (and starts no quiet
    // window of its own: the Dec axis never moved), so it ends at its first read, 250 ms in.
    driver->move_axis(1, 0.0);
    advance_for(clock, std::chrono::milliseconds(500));
    const int requests = st->requests.load();
    advance_for(clock, stopped_at + std::chrono::milliseconds(1900) - clock.now());
    CHECK(st->requests.load() == requests);
    advance_for(clock, std::chrono::milliseconds(300));
    CHECK(wait_until([&] { return st->requests.load() > requests; }, 2s));
    driver->set_connected(false);
}

// The handset answers nothing for 1.55 s after a stop of a moving axis (EQM-35 Pro, 2026-12-28). A poll that came due
// while the stop commands went out sent its `L` right behind them, and the next command waited for its timeout.
// The stop commands take 1 s here: the window that counts is the one the stop opens after them.
TEST_CASE("SynScan - a poll that meets the stop of a moving mount waits out the quiet window (#4213)",
          "[synscan][telescope][moveaxis][abort][timing]") {
    const bool abort = GENERATE(false, true);
    const bool sampling = GENERATE(false, true);  // the poll is between two exchanges, not just due
    CAPTURE(abort, sampling);
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    // A 5 s response timeout: the case holds the poll's `L`, and no sample may fail on a slow runner.
    auto driver = make_driver(server.port(), clock, 5000);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    driver->set_tracking(false);
    advance_for(clock, std::chrono::milliseconds(3500));
    driver->move_axis(0, 4.0);
    REQUIRE(server.wait_received());  // or the poll's `L` below reaches the fake in one read with the rate command
    advance_for(clock, std::chrono::milliseconds(200));

    std::atomic<bool> hold_next_poll{false};
    std::atomic<bool> stopping{false};
    std::atomic<bool> stop_seen{false};
    std::atomic<bool> window_signalled{false};
    std::atomic<bool> window_in_time{true};
    std::atomic<int> polls_after_stop{0};
    std::promise<void> poll_held;
    std::promise<void> window_open;
    struct Cleanup {
        alpacacore::TelescopeDriver& driver;
        alpacacore::test::FakeSynScanHandset& handset;
        ~Cleanup() {
            {
                std::lock_guard<std::mutex> lock(handset.before_reply_mutex);
                handset.before_reply = nullptr;
            }
            alpacacore::vendor::synscan::seams_for_testing(driver).wire_turn_wait.set({});
        }
    } cleanup{*driver, *st};
    // The stop queues for its wire turn after it has opened the quiet window.
    alpacacore::vendor::synscan::seams_for_testing(*driver).wire_turn_wait.set([&] {
        if (stopping.load() && !window_signalled.exchange(true)) window_open.set_value();
    });
    {
        std::lock_guard<std::mutex> lock(st->before_reply_mutex);
        st->before_reply = [&](const std::string& command) {
            if (stopping.load() && std::string_view("Lezp").find(command[0]) != std::string_view::npos) {
                ++polls_after_stop;  // an exchange of the poll: the stop sends none of these
            } else if (command[0] == 'L' && hold_next_poll.exchange(false)) {
                // The poll's `L` is not answered until the stop has opened the window.
                poll_held.set_value();
                window_in_time.store(window_open.get_future().wait_for(std::chrono::seconds(5)) ==
                                     std::future_status::ready);
            } else if (command[0] == (abort ? 'M' : 'P') && stopping.load() && !stop_seen.exchange(true)) {
                clock.advance(std::chrono::seconds(1));  // a poll comes due while the stop commands go out
            }
        };
    }
    if (sampling) {
        hold_next_poll = true;
        clock.advance(std::chrono::seconds(1));
        REQUIRE(poll_held.get_future().wait_for(std::chrono::seconds(5)) == std::future_status::ready);
    }
    stopping = true;
    abort ? driver->abort_slew() : driver->move_axis(0, 0.0);
    REQUIRE(stop_seen.load());
    CHECK(window_in_time.load());
    std::this_thread::sleep_for(std::chrono::milliseconds(150));  // a poll that does not wait is on the line by now
    CHECK(polls_after_stop.load() == 0);
    const auto stopped_at = clock.now();
    if (abort) {
        // AbortSlew's stop check would read the mount through the window. A Dec stop supersedes it (and opens no
        // window: the Dec axis never moved), so it ends at its first read, 250 ms in.
        driver->move_axis(1, 0.0);
        advance_for(clock, std::chrono::milliseconds(500));
        polls_after_stop = 0;
    }
    advance_for(clock, stopped_at + std::chrono::milliseconds(1900) - clock.now());
    CHECK(polls_after_stop.load() == 0);
    st->set_position("12AB0500,10000500#");
    advance_for(clock, std::chrono::milliseconds(300));
    CHECK(wait_until([&] { return polls_after_stop.load() > 0; }, 5s));
    // The sample that waited is the frame served: no later tick is due on this clock.
    CHECK(wait_until([&] { return std::abs(driver->get_declination() - 22.5) < 0.01; }, 5s));
    driver->set_connected(false);
}

// The handset acknowledges the stop commands late, after the blind send stopped reading: the '#' of one of them ended
// the next `L` at once, with no answer, and every reply after it was one behind (EQM-35 Pro, 2026-12-28).
TEST_CASE("SynScan - an acknowledgement that comes late does not answer the next query (#4213)",
          "[synscan][telescope][protocol]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    alpacacore::vendor::synscan::SynScanProtocolWrapper wrapper;
    REQUIRE(wrapper.connect(endpoint(server.port())));

    SECTION("before a query") {
        server.push("##0#");
        std::this_thread::sleep_for(std::chrono::milliseconds(50));  // the bytes are in the client's buffer
        const int reads_before = st->command_count('e');
        CHECK_NOTHROW(wrapper.get_ra_dec_raw(true));
        CHECK(st->command_count('e') == reads_before + 1);  // a reply that is not the pair is asked for again
    }
    SECTION("before a blind command") {
        // A blind send reads for its acknowledgement and ends at a '#'. A late '#' ended the first read at once, so
        // each read took the acknowledgement of the command before it, and the last one was left for the next query.
        std::atomic<int> stops{0};
        struct Cleanup {
            alpacacore::test::FakeSynScanHandset& handset;
            ~Cleanup() {
                std::lock_guard<std::mutex> lock(handset.before_reply_mutex);
                handset.before_reply = nullptr;
            }
        } cleanup{*st};
        {
            std::lock_guard<std::mutex> lock(st->before_reply_mutex);
            st->before_reply = [&](const std::string& command) {
                // The second stop command is acknowledged 20 ms late, well inside the 240 ms its send reads for (a
                // fake that stalls longer than that fails the count below, not the driver).
                if (command[0] == 'P' && ++stops == 2) std::this_thread::sleep_for(20ms);
            };
        }
        server.push("#");
        std::this_thread::sleep_for(std::chrono::milliseconds(50));  // the byte is in the client's buffer
        wrapper.move_axis_fixed_rate(1, 0);                          // two blind commands
        REQUIRE(stops.load() == 2);
        const int reads_before = st->command_count('e');
        CHECK_NOTHROW(wrapper.get_ra_dec_raw(true));
        CHECK(st->command_count('e') == reads_before + 1);
    }
    wrapper.disconnect();
}

TEST_CASE("SynScan PulseGuide - stopping RA with tracking off preserves a pending handset sample",
          "[synscan][telescope][pulseguiding][tracking]") {
    namespace sc = alpacacore::vendor::synscan;
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, 10s));
    driver->set_tracking(true);
    sc::set_status_poll_paused_for_testing(*driver, true);
    start_ra_pulse_parked(clock, *driver);
    driver->set_tracking(false);  // during the pulse
    REQUIRE_FALSE(driver->get_tracking());

    // The stop sends no tracking restore. A write of mode zero would discard the sampled keypad slew.
    st->report_slewing = true;
    sc::seams_for_testing(*driver).status_poll_after_sample.set([&] {
        clock.advance(200ms);
        REQUIRE(clock.wait_for_woken_settled(5s));
    });
    sc::poll_status_now_for_testing(*driver);
    sc::seams_for_testing(*driver).status_poll_after_sample.set({});
    CHECK(driver->get_slewing());
    driver->set_connected(false);
}

TEST_CASE("SynScan AbortSlew - a keypad slew from the last connection needs no stop check",
          "[synscan][telescope][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, 10s));
    driver->set_tracking(true);
    st->report_slewing = true;
    require_alpaca_error([&] { driver->pulse_guide(2, 500); }, alpacacore::AlpacaError::InvalidOperation);
    REQUIRE(driver->get_slewing());
    driver->set_connected(false);
    st->report_slewing = false;
    REQUIRE(alpacacore::test::settle_connected(*driver, true, 10s));
    REQUIRE_FALSE(driver->get_slewing());
    driver->abort_slew();
    // An idle abort starts no verifier. A stale control flag holds Slewing true until the clock advances.
    CHECK_FALSE(driver->get_slewing());
    driver->set_connected(false);
}

TEST_CASE("SynScan SlewToCoordinates - refuses after the keypad turned tracking off",
          "[synscan][telescope][slew][tracking]") {
    for (const bool async : {false, true}) {
        auto st = make_handset();
        alpacacore::test::FakeMountServer server(st->responder());
        REQUIRE(server.ok());
        auto driver = connect_with_stale_tracking(st, server);
        INFO("async " << async);
        require_alpaca_error(
            [&]() {
                if (async) {
                    driver->slew_to_coordinates_async(5.5, 20.0);
                } else {
                    driver->slew_to_coordinates(5.5, 20.0);
                }
            },
            alpacacore::AlpacaError::InvalidOperation);
        CHECK(st->goto_count.load() == 0);
        driver->set_connected(false);
    }
}

TEST_CASE("SynScan idle stops - still sent when the tracking read times out", "[synscan][telescope][tracking]") {
    for (const bool abort : {true, false}) {
        auto st = make_handset();
        alpacacore::test::FakeMountServer server(st->responder());
        REQUIRE(server.ok());
        auto driver = alpacacore::vendor::synscan::create_synscan_telescope(
            0, endpoint(server.port(), 300), alpacacore::vendor::synscan::SynScanVersion::V4);
        REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
        REQUIRE(driver->get_tracking());  // cache: mode 1
        st->reject_tracking_read = true;
        const int stops_before = st->command_count('P');
        const int writes_before = st->command_count('T');
        INFO("abort " << abort);
        if (abort) {
            REQUIRE_NOTHROW(driver->abort_slew());
        } else {
            REQUIRE_NOTHROW(driver->move_axis(0, 0.0));
        }
        CHECK(st->command_count('P') > stops_before);
        CHECK(st->command_count('T') == writes_before + 1);  // the cached mode, since the read failed
        driver->set_connected(false);
    }
}

// The first mode read of a session that fails still leaves the cache the polled mode: the idle stop restores it.
TEST_CASE("SynScan idle stops - a first tracking read that fails restores the mode the connect poll read",
          "[synscan][telescope][tracking]") {
    auto st = make_handset();
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::synscan::create_synscan_telescope(
        0, endpoint(server.port(), 300), alpacacore::vendor::synscan::SynScanVersion::V4);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    st->reject_tracking_read = true;
    const int writes_before = st->command_count('T');

    REQUIRE_NOTHROW(driver->abort_slew());

    REQUIRE(st->command_count('T') == writes_before + 1);
    const auto commands = st->command_snapshot();
    const auto last_t = std::find_if(commands.rbegin(), commands.rend(),
                                     [](const std::string& c) { return !c.empty() && c[0] == 'T'; });
    REQUIRE(last_t != commands.rend());
    CHECK(static_cast<int>(static_cast<unsigned char>((*last_t)[1])) == 1);
    driver->set_connected(false);
}

// A polled mode 0 (tracking off) seeds the cache too: the previous session's mode must not be restored over it.
TEST_CASE("SynScan idle stops - a first tracking read that fails keeps a tracking-off mode the connect poll read",
          "[synscan][telescope][tracking]") {
    auto st = make_handset();
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::synscan::create_synscan_telescope(
        0, endpoint(server.port(), 300), alpacacore::vendor::synscan::SynScanVersion::V4);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    REQUIRE_NOTHROW(driver->abort_slew());  // the first session's cache: mode 1, read from the handset
    driver->set_connected(false);
    st->tracking_mode = 0;  // the keypad turns tracking off between the sessions
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    st->reject_tracking_read = true;
    const int writes_before = st->command_count('T');

    REQUIRE_NOTHROW(driver->abort_slew());

    CHECK(st->command_count('T') == writes_before);
    CHECK(st->tracking_mode.load() == 0);
    driver->set_connected(false);
}

// The first refresh of a session reads the handset even while the handset slews (a keypad GOTO): seeding the cache
// from the polled frame would take the keypad's change of mode away.
TEST_CASE("SynScan Tracking - the first mode read of a session asks the handset while it slews",
          "[synscan][telescope][tracking]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);
    st->tracking_mode = 2;      // the keypad changed the mode after the connect poll read 1
    st->report_slewing = true;  // and started a GOTO
    const int reads_before = st->command_count('t');

    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(5.5, 20.0));  // its Tracking check refreshes the mode

    CHECK(st->command_count('t') == reads_before + 1);
    driver->set_connected(false);
}

// A slew body that was superseded and has not returned yet is still the slot's body: a refresh answers from the
// driver and sends no `t` read, which would queue behind the body's own exchange.
TEST_CASE("SynScan Tracking - a refresh while a superseded slew body has not returned sends no mode read",
          "[synscan][telescope][tracking]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);
    alpacacore::test::Latch body_held;
    alpacacore::vendor::synscan::seams_for_testing(*driver).slew_spawn.set([&](std::function<void()> body) {
        return std::thread([&, body = std::move(body)] {
            body_held.block();  // the body has not started: it has sent nothing and is not done
            body();
        });
    });
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(5.5, 20.0));  // reads the mode: the cache is valid
    REQUIRE(body_held.wait_entered());
    REQUIRE_NOTHROW(driver->move_axis(1, 1.0));  // takes the mount from the GOTO: its claim ends
    const int reads_before = st->command_count('t');

    REQUIRE_NOTHROW(driver->move_axis(0, 0.5));  // refreshes the mode before it moves RA

    CHECK(st->command_count('t') == reads_before);
    body_held.release();
    REQUIRE_NOTHROW(driver->move_axis(0, 0.0));
    REQUIRE_NOTHROW(driver->move_axis(1, 0.0));
    driver->set_connected(false);
}

// A keypad slew that ends takes the Sync's estimate of the position with it: the next position served is the handset's.
TEST_CASE("SynScan PulseGuide - a keypad slew that ends drops the position estimate a Sync left",
          "[synscan][telescope][pulseguiding]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);
    const double ra = driver->get_right_ascension();
    const double dec = driver->get_declination();
    REQUIRE_NOTHROW(driver->sync_to_coordinates(ra + 0.2, dec));  // 3 degrees: inside the Sync bound
    REQUIRE(driver->get_right_ascension() == Catch::Approx(ra + 0.2));

    st->report_slewing = true;  // a keypad slew: the PulseGuide gate reads it
    require_alpaca_error([&] { driver->pulse_guide(2, 500); }, alpacacore::AlpacaError::InvalidOperation);
    st->report_slewing = false;                                         // and its end
    alpacacore::vendor::synscan::poll_status_now_for_testing(*driver);  // the frame is the handset's position again
    REQUIRE_NOTHROW(driver->pulse_guide(2, 500));

    CHECK(driver->get_right_ascension() == Catch::Approx(ra).margin(0.05));
    REQUIRE(advance_until(clock, [&] { return !driver->get_is_pulse_guiding(); }));
    driver->set_connected(false);
}

TEST_CASE("SynScan stops - restore the mode the handset held when the motion started",
          "[synscan][telescope][tracking]") {
    // The keypad moved tracking from 1 to 2 before the motion; the stop restores 2, not the cached 1.
    for (const int site : {0, 1, 2}) {
        auto st = make_handset();
        alpacacore::test::FakeMountServer server(st->responder());
        REQUIRE(server.ok());
        auto driver = connect_with_stale_tracking(st, server);
        st->tracking_mode = 2;
        const int writes_before = st->command_count('T');
        INFO("stop site " << site);
        if (site == 0) {
            driver->abort_slew();
        } else if (site == 1) {
            driver->move_axis(0, 0.5);
            driver->move_axis(0, 0.0);
        } else {
            driver->pulse_guide(2, 200);
            REQUIRE(wait_until([&]() { return !driver->get_is_pulse_guiding(); }, 3s));
        }
        const auto commands = st->command_snapshot();
        REQUIRE(st->command_count('T') == writes_before + 1);
        const auto last_t = std::find_if(commands.rbegin(), commands.rend(),
                                         [](const std::string& c) { return !c.empty() && c[0] == 'T'; });
        REQUIRE(last_t != commands.rend());
        CHECK(static_cast<int>(static_cast<unsigned char>((*last_t)[1])) == 2);
        driver->set_connected(false);
    }
}

TEST_CASE("SynScan AbortSlew - a finished RA pulse no longer counts as running when the keypad changes tracking",
          "[synscan][telescope][pulseguiding][tracking]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    REQUIRE(driver->get_tracking());
    const int restores_before = st->command_count('T');
    driver->pulse_guide(2, 100);
    // The pulse thread sends its stop's `T` restore in real time, after the clock has reached the pulse's end, and the
    // driver holds the mode that `T` wrote for kTrackingReadSettle from the clock time it ran at. Leaping the clock
    // 5 s at once on a loaded runner put that time near 5 s, so the abort below still fell inside the hold, skipped
    // its read of the keypad's mode and wrote its own `T`. Step in small settled steps until the restore has landed,
    // so it is anchored near the pulse's end, then pass the hold.
    REQUIRE(wait_until([&] {
        clock.advance(std::chrono::milliseconds(100));
        clock.wait_for_woken_settled(std::chrono::seconds(2));
        return st->command_count('T') == restores_before + 1 && st->tracking_mode.load() == 1;
    }));
    // No getter is read while waiting: only IsPulseGuiding clears the driver's pulse flag, and the pulse's end
    // time (duration plus completion delay) has passed by now. The wait also outlasts the 3 s the driver holds the
    // mode its pulse-end restore wrote (kTrackingReadSettle): a keypad change inside that window is not seen.
    advance_for(clock, std::chrono::milliseconds(5000));
    st->tracking_mode = 0;
    const int writes_before = st->command_count('T');
    REQUIRE_NOTHROW(driver->abort_slew());
    CHECK(st->command_count('T') == writes_before);
    CHECK(st->tracking_mode.load() == 0);
    driver->set_connected(false);
}

// The handset turns tracking off when an RA move starts, so a stop that read `t` while the motion ran would see 0 and
// leave the mount not tracking. Each case starts at mode 2 and the stop must write it back.
namespace {
int last_tracking_write(FakeSynScanHandset& st) {
    const auto commands = st.command_snapshot();
    const auto last_t = std::find_if(commands.rbegin(), commands.rend(),
                                     [](const std::string& c) { return !c.empty() && c[0] == 'T'; });
    return last_t == commands.rend() ? -1 : static_cast<int>(static_cast<unsigned char>((*last_t)[1]));
}

std::unique_ptr<alpacacore::TelescopeDriver> connect_tracking_mode_2(const std::shared_ptr<FakeSynScanHandset>& st,
                                                                     alpacacore::test::FakeMountServer& server) {
    auto driver = alpacacore::vendor::synscan::create_synscan_telescope(
        0, endpoint(server.port()), alpacacore::vendor::synscan::SynScanVersion::V4);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    st->tracking_mode = 2;
    REQUIRE(driver->get_tracking());
    return driver;
}

// How a case leaves a tracking restore that did not land: the RA rate command and its stop replaced tracking on the
// handset (mode 0), the `T` that should have resumed it timed out, and Tracking reads false.
enum class FailedRestore : std::uint8_t { RefusedPulseTimer, MoveAxisStop };

void fail_tracking_restore(alpacacore::TelescopeDriver& driver, FakeSynScanHandset& st, FailedRestore how) {
    st.reject_tracking = true;
    if (how == FailedRestore::RefusedPulseTimer) {
        alpacacore::vendor::synscan::seams_for_testing(driver).pulse_spawn.set(
            [](std::function<void()>) -> std::thread {
                throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
            });
        CHECK_THROWS_AS(driver.pulse_guide(2, 200), alpacacore::AlpacaException);
        alpacacore::vendor::synscan::seams_for_testing(driver).pulse_spawn.set(
            [](std::function<void()> body) { return std::thread(std::move(body)); });
    } else {
        driver.move_axis(0, 0.5);
        CHECK_THROWS_AS(driver.move_axis(0, 0.0), alpacacore::AlpacaException);
    }
    st.reject_tracking = false;
    REQUIRE(st.tracking_mode.load() == 0);  // the handset is not tracking
    REQUIRE_FALSE(driver.get_tracking());   // and the driver says so
}
}  // namespace

// The handset's mode 0 after a failed restore is the driver's own unfinished stop, not a keypad change: the next RA
// motion keeps the mode the client asked for and its end restores it. Before the fix the pulse read that 0 as the mode
// to restore, ran the motor at the guide rate alone and ended with a plain stop, so the mount stayed untracked.
TEST_CASE("SynScan pulse guide - the next RA pulse restores tracking after a failed restore",
          "[synscan][telescope][pulseguiding][tracking]") {
    for (const FailedRestore how : {FailedRestore::RefusedPulseTimer, FailedRestore::MoveAxisStop}) {
        INFO("failed restore " << static_cast<int>(how));
        alpacacore::test::FakeTaskClock clock;
        auto st = make_handset(clock);
        alpacacore::test::FakeMountServer server(st->responder());
        REQUIRE(server.ok());
        auto driver = make_driver(server.port(), clock);
        REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
        driver->set_tracking(true);
        REQUIRE(st->tracking_mode.load() == 2);
        fail_tracking_restore(*driver, *st, how);

        const int writes_before = st->command_count('T');
        start_ra_pulse_parked(clock, *driver);
        REQUIRE(advance_until_pulse_ended(clock, *driver, [&] { return st->command_count('T') > writes_before; }));
        CHECK(st->command_count('T') == writes_before + 1);
        CHECK(last_tracking_write(*st) == 2);
        CHECK(st->tracking_mode.load() == 2);
        CHECK(driver->get_tracking());
        driver->set_connected(false);
    }
}

// The same failed restore, ended by the client's own stop instead of a pulse: AbortSlew, a bare MoveAxis(0, 0) and a
// new RA jog's stop each send the requested mode, not the handset's 0.
TEST_CASE("SynScan stops - AbortSlew and MoveAxis restore tracking after a failed restore",
          "[synscan][telescope][tracking][abort][moveaxis]") {
    enum class Stop : std::uint8_t { AbortSlew, MoveAxisStop, RaJog };
    for (const Stop stop : {Stop::AbortSlew, Stop::MoveAxisStop, Stop::RaJog}) {
        INFO("stop " << static_cast<int>(stop));
        alpacacore::test::FakeTaskClock clock;
        auto st = make_handset(clock);
        alpacacore::test::FakeMountServer server(st->responder());
        REQUIRE(server.ok());
        auto driver = make_driver(server.port(), clock);
        REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
        driver->set_tracking(true);
        fail_tracking_restore(*driver, *st, FailedRestore::MoveAxisStop);

        const int writes_before = st->command_count('T');  // the log holds the rejected `T` too
        if (stop == Stop::AbortSlew) {
            REQUIRE_NOTHROW(driver->abort_slew());
        } else if (stop == Stop::MoveAxisStop) {
            REQUIRE_NOTHROW(driver->move_axis(0, 0.0));
        } else {
            driver->move_axis(0, 0.5);
            REQUIRE_NOTHROW(driver->move_axis(0, 0.0));
        }
        CHECK(st->command_count('T') == writes_before + 1);
        CHECK(last_tracking_write(*st) == 2);
        CHECK(st->tracking_mode.load() == 2);
        CHECK(driver->get_tracking());
        driver->set_connected(false);
    }
}

// A Tracking=false write that times out after a failed restore is still the client's latest request: the next RA
// stop must not send the older mode 2 and turn tracking back on. Before the fix the cache kept 2, and AbortSlew or
// MoveAxis(0, 0) sent `T 2`. A PulseGuide is refused then, with Tracking off.
TEST_CASE("SynScan Tracking - a failed Tracking=false after a failed restore keeps tracking off",
          "[synscan][telescope][tracking][abort][moveaxis][pulseguiding]") {
    enum class Stop : std::uint8_t { AbortSlew, MoveAxisStop, RaPulse };
    for (const Stop stop : {Stop::AbortSlew, Stop::MoveAxisStop, Stop::RaPulse}) {
        INFO("stop " << static_cast<int>(stop));
        alpacacore::test::FakeTaskClock clock;
        auto st = make_handset(clock);
        alpacacore::test::FakeMountServer server(st->responder());
        REQUIRE(server.ok());
        auto driver = make_driver(server.port(), clock);
        REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
        driver->set_tracking(true);
        fail_tracking_restore(*driver, *st, FailedRestore::MoveAxisStop);
        st->reject_tracking = true;
        CHECK_THROWS_AS(driver->set_tracking(false), alpacacore::AlpacaException);
        st->reject_tracking = false;

        const int writes_before = st->command_count('T');  // the log holds the rejected `T 0` too
        if (stop == Stop::AbortSlew) {
            REQUIRE_NOTHROW(driver->abort_slew());
        } else if (stop == Stop::MoveAxisStop) {
            REQUIRE_NOTHROW(driver->move_axis(0, 0.0));
        } else {
            require_alpaca_error([&] { driver->pulse_guide(2, 200); }, alpacacore::AlpacaError::InvalidOperation);
        }
        CHECK(st->command_count('T') == writes_before);
        CHECK(st->tracking_mode.load() == 0);
        CHECK_FALSE(driver->get_tracking());
        driver->set_connected(false);
    }
}

TEST_CASE("SynScan MoveAxis - stopping an RA jog restores the mode the handset held before it",
          "[synscan][telescope][moveaxis][tracking]") {
    auto st = make_handset();
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = connect_tracking_mode_2(st, server);
    driver->move_axis(0, 0.5);
    REQUIRE(st->tracking_mode.load() == 0);  // the jog replaced tracking
    driver->move_axis(0, 0.0);
    CHECK(last_tracking_write(*st) == 2);
    CHECK(st->tracking_mode.load() == 2);
    driver->set_connected(false);
}

TEST_CASE("SynScan AbortSlew - during an RA pulse restores the mode the handset held before it",
          "[synscan][telescope][pulseguiding][abort][tracking]") {
    auto st = make_handset();
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = connect_tracking_mode_2(st, server);
    driver->pulse_guide(2, 1500);
    REQUIRE(driver->get_is_pulse_guiding());
    REQUIRE_NOTHROW(driver->abort_slew());
    CHECK(last_tracking_write(*st) == 2);
    CHECK(st->tracking_mode.load() == 2);
    driver->set_connected(false);
}

TEST_CASE("SynScan PulseGuide - a pulse replaced mid-pulse restores the mode held before the first",
          "[synscan][telescope][pulseguiding][tracking]") {
    auto st = make_handset();
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = connect_tracking_mode_2(st, server);
    driver->pulse_guide(2, 1500);
    REQUIRE(driver->get_is_pulse_guiding());
    driver->pulse_guide(2, 200);
    REQUIRE(wait_until([&]() { return !driver->get_is_pulse_guiding(); }, 4s));
    CHECK(last_tracking_write(*st) == 2);
    CHECK(st->tracking_mode.load() == 2);
    driver->set_connected(false);
}

TEST_CASE("SynScan MoveAxis - a Dec jog does not hide a keypad change from the next RA jog",
          "[synscan][telescope][moveaxis][tracking]") {
    auto st = make_handset();
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = connect_with_stale_tracking(st, server);  // cache 1, handset 0
    const int writes_before = st->command_count('T');
    driver->move_axis(1, 0.5);
    driver->move_axis(0, 0.5);
    driver->move_axis(0, 0.0);
    CHECK(st->command_count('T') == writes_before);
    driver->move_axis(1, 0.0);
    driver->set_connected(false);
}

// #2069: a Tracking write that reaches the wire ahead of the end of an RA pulse is the mode that stays. The write is
// parked inside the handset so the pulse end wakes while it is on the wire, with the mode it cached before the write
// landed; the end then sends its stop and restore behind it, in the wire turn, and must not put the old mode back.
TEST_CASE("SynScan PulseGuide - the end of an RA pulse leaves a Tracking write that reached the wire first",
          "[synscan][telescope][pulseguiding][tracking]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock, 10000);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    driver->set_tracking(true);
    driver->pulse_guide(2, 500);

    st->hold_tracking_write = true;
    std::thread client([&] { driver->set_tracking(false); });
    REQUIRE(st->wait_tracking_write_held());

    // The pulse is over; its body wakes and reads the mode while the write is still parked.
    const int stops_before = st->command_count('P');
    // Stepped until the body's timer fires: it may not have parked on the clock yet when the pulse call returned.
    // The write is still parked, so the body can only be woken, not past its turn.
    REQUIRE(wait_until([&]() { return clock.waiter_count() >= 1; }, 4s));
    clock.advance(std::chrono::milliseconds(600));
    clock.wait_for_woken_settled(std::chrono::milliseconds(300));
    st->release_tracking_write();
    client.join();

    // The pulse end's stop is on the wire; its cache write-through ran in the same turn, so Tracking is still off.
    REQUIRE(advance_until(clock, [&]() { return st->command_count('P') > stops_before; }));
    CHECK_FALSE(driver->get_tracking());
    driver->set_connected(false);  // joins the pulse body, which has sent or skipped its stop and restore
    CHECK(st->tracking_mode.load() == 0);
}

// The pulse end now waits in the wire turn, so a disconnect that joins it must still return once the turn comes.
TEST_CASE("SynScan PulseGuide - a disconnect joins a pulse end that waits for its wire turn",
          "[synscan][telescope][pulseguiding][disconnect]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock, 10000);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    driver->set_tracking(true);
    driver->pulse_guide(2, 500);

    st->hold_tracking_write = true;
    // The held write may finish or be ended by the disconnect's interrupt ("the link is closing", NotConnected); an
    // exception escaping this thread would be std::terminate, so it is caught and judged after the join.
    std::optional<int> client_error;
    std::thread client([&] {
        try {
            driver->set_tracking(false);
        } catch (const alpacacore::AlpacaException& ex) {
            client_error = ex.error_code();
        }
    });
    REQUIRE(st->wait_tracking_write_held());
    clock.advance(std::chrono::milliseconds(600));
    clock.wait_for_woken_settled(std::chrono::milliseconds(300));

    auto disconnected = std::async(std::launch::async, [&] { driver->set_connected(false); });
    st->release_tracking_write();
    client.join();
    if (client_error) CHECK(*client_error == alpacacore::AlpacaError::NotConnected);
    REQUIRE(disconnected.wait_for(std::chrono::seconds(10)) == std::future_status::ready);
    disconnected.get();
    CHECK_FALSE(driver->get_connected());
}

// Decision 0022 rule 2 (#1836), a cancel clears the window: a pulse cut short by MoveAxis(axis, 0), a slew, Park or
// AbortSlew keeps its window only while that canceller runs, as the RA guard against reading the `t` 0 its blind stop
// left. A canceller that fails or is refused clears it on its way out, so IsPulseGuiding does not stay true over a
// stopped axis for the rest of the cut-short pulse. Each first pulse is 3 s on a fake clock that never advances, and
// a failed send over TCP is a hangup, a lost link at once (decision 0009 rule 2a, #2718): the getters then answer
// NotConnected, so a case checks what reached the handset, get_connected() and that NotConnected.

// #2263: a replacement supersedes the older pulse only once its own rate command has landed. Here the handset hangs
// up on a status read before the replacement, a lost link at once over TCP (decision 0009 rule 2a, #2718): the
// replacement answers NotConnected, no stop of the older pulse reaches the handset, and the getters answer
// NotConnected. The #2263 premise, a rate command that fails on a link that stays up, is the case "SynScan hold
// window - a replacement whose rate command fails leaves the older pulse running".
TEST_CASE("SynScan hold window - a replacement pulse over a lost link answers NotConnected and stops nothing",
          "[synscan][telescope][hold-window][pulseguiding][motion-owner]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock, 300);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    driver->set_tracking(true);
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);

    driver->pulse_guide(3, 3000);  // West: RA
    REQUIRE(driver->get_is_pulse_guiding());
    const int rate_commands = st->command_count('P');
    // The handset hangs up on a status read, so the replacement's rate command is the first send that fails.
    server.hang_up_on("L");
    alpacacore::vendor::synscan::poll_status_now_for_testing(*driver);
    // The rate command's own failure, not a slewing refusal: the older pulse was never stopped, so no failed stop of
    // it marked the axis as moving.
    // The status read's hangup lost the link at once (decision 0009 rule 2a, #2718), so the replacement is refused as
    // NotConnected and the getters answer NotConnected rather than the put-back window.
    require_alpaca_error([&] { driver->pulse_guide(2, 500); }, alpacacore::AlpacaError::NotConnected);
    CHECK(st->command_count('P') == rate_commands);  // no stop of the older pulse reached the handset
    CHECK_FALSE(driver->get_connected());
    require_alpaca_error([&] { static_cast<void>(driver->get_is_pulse_guiding()); },
                         alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { static_cast<void>(driver->get_slewing()); }, alpacacore::AlpacaError::NotConnected);
    driver->set_connected(false);
}

// #2263: a moving MoveAxis supersedes the pulse on its axis only once its own rate has landed. Here the handset hangs
// up on a status read before it, a lost link at once over TCP (decision 0009 rule 2a, #2718): the MoveAxis answers
// NotConnected, no stop of the Dec pulse reaches the handset, and IsPulseGuiding answers NotConnected. The #2263
// premise, a MoveAxis send that fails on a link that stays up, is the case "SynScan hold window - a MoveAxis whose
// send fails leaves the pulse on its axis running".
TEST_CASE("SynScan hold window - a MoveAxis over a lost link answers NotConnected and stops no pulse",
          "[synscan][telescope][hold-window][pulseguiding][moveaxis][motion-owner]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock, 300);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);

    driver->pulse_guide(0, 3000);  // North: Dec
    REQUIRE(driver->get_is_pulse_guiding());
    const int rate_commands = st->command_count('P');
    // The handset hangs up on a status read, so the MoveAxis's rate command is the first send that fails.
    server.hang_up_on("L");
    alpacacore::vendor::synscan::poll_status_now_for_testing(*driver);
    // The status read's hangup lost the link at once (decision 0009 rule 2a, #2718): NotConnected, not the pulse's
    // window.
    require_alpaca_error([&] { driver->move_axis(1, 0.5); }, alpacacore::AlpacaError::NotConnected);
    CHECK(st->command_count('P') == rate_commands);  // no stop of the pulse reached the handset
    CHECK_FALSE(driver->get_connected());
    require_alpaca_error([&] { static_cast<void>(driver->get_is_pulse_guiding()); },
                         alpacacore::AlpacaError::NotConnected);
    driver->set_connected(false);
}

// The success path of the same canceller: an RA MoveAxis stop that cuts a pulse short owns the axis and its restore,
// so the window it clears leaves no restore owed and Tracking stays true.
TEST_CASE("SynScan hold window - an RA MoveAxis stop that cuts a pulse short keeps Tracking true",
          "[synscan][telescope][hold-window][pulseguiding][moveaxis]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock, 300);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    driver->set_tracking(true);
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);
    const int mode = st->tracking_mode.load();
    REQUIRE(mode > 0);

    driver->pulse_guide(3, 3000);  // West: RA
    REQUIRE(driver->get_is_pulse_guiding());
    driver->move_axis(0, 0.0);
    CHECK(st->tracking_mode.load() == mode);
    CHECK_FALSE(driver->get_is_pulse_guiding());
    CHECK(driver->get_tracking());
    driver->set_connected(false);
}

// Park with no stored park position reads the position before it claims anything; a read the handset never answers
// refuses it. #2416: a refused Park supersedes nothing, so the pulse it found keeps its axis and its window and
// nothing stops it.
TEST_CASE("SynScan hold window - a refused Park leaves a running pulse alone (#2416)",
          "[synscan][telescope][hold-window][pulseguiding][park]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    st->no_location.store(true);  // no site: Park parks where the mount is, so it reads the position (#3204)
    std::atomic<bool> silent_position{false};
    alpacacore::test::FakeMountServer server(
        [&silent_position, inner = st->responder()](const std::string& chunk) -> std::string {
            if (silent_position.load() && !chunk.empty() && (chunk[0] == 'e' || chunk[0] == 'E')) {
                return "";  // no reply: the position read times out
            }
            return inner(chunk);
        });
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock, 300);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);

    driver->pulse_guide(0, 3000);  // North: Dec
    REQUIRE(driver->get_is_pulse_guiding());
    const int rate_commands = st->command_count('P');
    silent_position.store(true);
    REQUIRE_THROWS(driver->park());
    silent_position.store(false);
    CHECK_FALSE(driver->get_at_park());
    CHECK(driver->get_is_pulse_guiding());
    CHECK(st->command_count('P') == rate_commands);  // nothing stopped the pulse's axis
    driver->set_connected(false);
}

// The handset hangs up on the cancel-GOTO, after the cut-short pulse's blind stop has landed, so the axis stops that
// follow fail. A reply timeout on the cancel does not fail AbortSlew, so the hangup is the only failure here, and over
// TCP it is a lost link at once (decision 0009 rule 2a, #2718): AbortSlew throws, Connected reads false, and
// IsPulseGuiding and Tracking answer NotConnected. The cleared window and the owed restore (Tracking false) of an
// AbortSlew whose stops fail on a link that stays up is the case "SynScan hold window - an AbortSlew whose stop
// fails clears the window of a pulse it cut short".
TEST_CASE("SynScan hold window - an AbortSlew whose stop meets a lost link answers NotConnected",
          "[synscan][telescope][hold-window][pulseguiding][abort]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock, 300);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    driver->set_tracking(true);
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);

    driver->pulse_guide(3, 3000);  // West: RA
    REQUIRE(driver->get_is_pulse_guiding());
    server.hang_up_on("M");
    require_alpaca_error([&] { driver->abort_slew(); }, alpacacore::AlpacaError::DriverException);
    CHECK_FALSE(driver->get_connected());
    require_alpaca_error([&] { static_cast<void>(driver->get_is_pulse_guiding()); },
                         alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { static_cast<void>(driver->get_tracking()); }, alpacacore::AlpacaError::NotConnected);
    driver->set_connected(false);
}

// #2263, decision 0006 rule 3: a new motion command supersedes the pulse on its own axis and never joins it. The old
// pulse body then sends that axis nothing (no blind stop, no end-of-pulse stop or restore) and touches no driver
// state; the newer command owns the axis. A pulse on the other axis keeps running. Every first pulse below runs on a
// fake clock that a case steps itself, with the status poll paused so the handset's log holds only the motion.
namespace {

struct ParkedPulse {
    std::thread::id body;
    std::shared_future<void> ended;  // ready once the body has returned
};

// Starts a pulse whose body signals when it returns, and waits until that body is parked on the clock. Later pulses
// on the same driver run through the hook unsignalled.
ParkedPulse start_pulse_parked(alpacacore::test::FakeTaskClock& clock, alpacacore::TelescopeDriver& driver,
                               int direction, int duration_ms) {
    auto ended = std::make_shared<std::promise<void>>();
    auto started = std::make_shared<std::promise<std::thread::id>>();
    auto first = std::make_shared<std::atomic<bool>>(false);
    alpacacore::vendor::synscan::seams_for_testing(driver).pulse_spawn.set(
        [ended, started, first](std::function<void()> body) {
            if (first->exchange(true)) {
                return std::thread(std::move(body));
            }
            std::thread thread([body = std::move(body), ended] {
                body();
                ended->set_value();
            });
            started->set_value(thread.get_id());
            return thread;
        });
    ParkedPulse pulse;
    pulse.ended = ended->get_future().share();
    driver.pulse_guide(direction, duration_ms);
    auto body = started->get_future();
    REQUIRE(body.wait_for(std::chrono::seconds(5)) == std::future_status::ready);
    pulse.body = body.get();
    REQUIRE(clock.wait_for_waiter_thread(pulse.body, std::chrono::milliseconds(5000)));
    return pulse;
}

bool returned(const ParkedPulse& pulse) {
    return pulse.ended.wait_for(std::chrono::seconds(5)) == std::future_status::ready;
}

// Names the next pulse body the driver spawns. A pulse started after start_pulse_parked() runs through that call's
// hook unnamed, so a case that steps such a pulse to its end installs this hook first.
std::shared_future<std::thread::id> name_next_pulse_body(alpacacore::TelescopeDriver& driver) {
    auto id = std::make_shared<std::promise<std::thread::id>>();
    auto named = std::make_shared<std::atomic<bool>>(false);
    auto body = id->get_future().share();
    alpacacore::vendor::synscan::seams_for_testing(driver).pulse_spawn.set([id, named](std::function<void()> fn) {
        std::thread thread(std::move(fn));
        if (!named->exchange(true)) {
            id->set_value(thread.get_id());
        }
        return thread;
    });
    return body;
}

// Steps a pulse named by name_next_pulse_body() to its end: waits until its body is parked on the clock, steps until
// its window closes (the body's wait, due before that, has run out), then waits in real time for `ended`, the body's
// own end command on the wire. Stepping until `ended` instead let a loaded runner spend every step of advance_until()
// before the woken body got to send its command.
bool step_pulse_to_end(alpacacore::test::FakeTaskClock& clock, alpacacore::TelescopeDriver& driver,
                       const std::shared_future<std::thread::id>& body, const std::function<bool()>& ended) {
    if (body.wait_for(std::chrono::seconds(5)) != std::future_status::ready ||
        !clock.wait_for_waiter_thread(body.get(), std::chrono::milliseconds(5000))) {
        return false;
    }
    return advance_until(clock, [&] { return !driver.get_is_pulse_guiding(); }) && wait_until(ended, 5s);
}

// Zero-rate variable-rate commands on `device` (16 RA, 17 Dec): two per axis stop.
int zero_rate_commands(FakeSynScanHandset& st, int device) {
    const auto commands = st.command_snapshot();
    return static_cast<int>(std::count_if(commands.begin(), commands.end(), [device](const std::string& command) {
        return is_variable_rate_command(command, device) && is_zero_rate_command(command);
    }));
}

// The last variable-rate command on `device` is a non-zero rate: the axis is still moving.
bool last_rate_moves(FakeSynScanHandset& st, int device) {
    const auto commands = st.command_snapshot();
    for (auto it = commands.rbegin(); it != commands.rend(); ++it) {
        if (is_variable_rate_command(*it, device)) {
            return !is_zero_rate_command(*it);
        }
    }
    return false;
}

struct PulseAxis {
    const char* name;
    int direction;  // the PulseGuide direction: 0 North (Dec), 3 West (RA)
    int axis;       // the MoveAxis axis
    int device;     // the motor: 16 RA, 17 Dec
};
constexpr PulseAxis kPulseAxes[] = {{"Dec", 0, 1, 17}, {"RA", 3, 0, 16}};

std::unique_ptr<alpacacore::TelescopeDriver> make_tracking_driver(alpacacore::test::FakeTaskClock& clock, int port,
                                                                  int timeout_ms = 1000) {
    auto driver = make_driver(port, clock, timeout_ms);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    driver->set_tracking(true);
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);
    return driver;
}

}  // namespace

TEST_CASE("SynScan PulseGuide - a second pulse on an axis supersedes the first without a join or a stop (#2263)",
          "[synscan][telescope][pulseguiding][motion-owner]") {
    for (const auto& a : kPulseAxes) {
        INFO(a.name);
        alpacacore::test::FakeTaskClock clock;
        auto st = make_handset(clock);
        alpacacore::test::FakeMountServer server(st->responder());
        REQUIRE(server.ok());
        auto driver = make_tracking_driver(clock, server.port());

        const ParkedPulse first = start_pulse_parked(clock, *driver, a.direction, 3000);
        const int stops = zero_rate_commands(*st, a.device);
        const int tracking_writes = st->command_count('T');
        const auto replacement = name_next_pulse_body(*driver);
        driver->pulse_guide(a.direction, 3000);
        REQUIRE(returned(first));                           // woken by the supersede; a join would also have ended it
        CHECK(zero_rate_commands(*st, a.device) == stops);  // the old body sent no stop: the replacement owns the axis
        CHECK(st->command_count('T') == tracking_writes);
        CHECK(last_rate_moves(*st, a.device));
        CHECK(driver->get_is_pulse_guiding());

        // The replacement's own end still stops the axis (Dec) or hands it back to tracking (RA). IsPulseGuiding
        // turns false when the pulse window closes on the clock, before the woken body sends its end command, so the
        // wait for that command is on the handset's log (#2431).
        if (a.device == 17) {
            CHECK(step_pulse_to_end(clock, *driver, replacement,
                                    [&] { return zero_rate_commands(*st, a.device) > stops; }));
        } else {
            CHECK(step_pulse_to_end(clock, *driver, replacement,
                                    [&] { return st->command_count('T') > tracking_writes; }));
        }
        driver->set_connected(false);
    }
}

TEST_CASE("SynScan MoveAxis - a MoveAxis on the axis of a running pulse supersedes it without a join or a stop (#2263)",
          "[synscan][telescope][pulseguiding][moveaxis][motion-owner]") {
    for (const auto& a : kPulseAxes) {
        INFO(a.name);
        alpacacore::test::FakeTaskClock clock;
        auto st = make_handset(clock);
        alpacacore::test::FakeMountServer server(st->responder());
        REQUIRE(server.ok());
        auto driver = make_tracking_driver(clock, server.port());

        const ParkedPulse pulse = start_pulse_parked(clock, *driver, a.direction, 3000);
        const int stops = zero_rate_commands(*st, a.device);
        const int tracking_writes = st->command_count('T');
        driver->move_axis(a.axis, 0.5);
        REQUIRE(returned(pulse));
        CHECK(zero_rate_commands(*st, a.device) == stops);
        CHECK_FALSE(driver->get_is_pulse_guiding());
        CHECK(driver->get_slewing());

        // Past the end the pulse would have had: its body is gone, so nothing stops the jog or restores tracking.
        clock.advance(std::chrono::seconds(5));
        clock.wait_for_woken_settled(std::chrono::seconds(2));
        CHECK(zero_rate_commands(*st, a.device) == stops);
        CHECK(st->command_count('T') == tracking_writes);
        CHECK(last_rate_moves(*st, a.device));

        driver->move_axis(a.axis, 0.0);
        CHECK(zero_rate_commands(*st, a.device) > stops);
        CHECK_FALSE(driver->get_slewing());
        driver->set_connected(false);
    }
}

TEST_CASE("SynScan MoveAxis - a MoveAxis on one axis leaves the pulse on the other axis running (#2263)",
          "[synscan][telescope][pulseguiding][moveaxis][motion-owner]") {
    for (const auto& a : kPulseAxes) {
        INFO(a.name);
        alpacacore::test::FakeTaskClock clock;
        auto st = make_handset(clock);
        alpacacore::test::FakeMountServer server(st->responder());
        REQUIRE(server.ok());
        auto driver = make_tracking_driver(clock, server.port());

        const ParkedPulse pulse = start_pulse_parked(clock, *driver, a.direction, 2000);
        const int stops = zero_rate_commands(*st, a.device);
        const int tracking_writes = st->command_count('T');
        const int other_axis = 1 - a.axis;
        driver->move_axis(other_axis, 0.5);
        CHECK(driver->get_is_pulse_guiding());
        CHECK(zero_rate_commands(*st, a.device) == stops);
        CHECK(last_rate_moves(*st, a.device));
        CHECK(pulse.ended.wait_for(std::chrono::milliseconds(0)) == std::future_status::timeout);

        // The pulse runs to its own end and stops its axis (Dec) or hands it back to tracking (RA).
        REQUIRE(advance_until(clock, [&] { return !driver->get_is_pulse_guiding(); }));
        REQUIRE(returned(pulse));
        if (a.device == 17) {
            CHECK(zero_rate_commands(*st, a.device) > stops);
        } else {
            CHECK(st->command_count('T') > tracking_writes);
        }
        driver->move_axis(other_axis, 0.0);
        driver->set_connected(false);
    }
}

// SynScan already refused a pulse during a slew or a park (open-astro#775); pinned here for the policy table: the
// refusal claims nothing, so the slew or park keeps running and the axes get no command. A Park in flight keeps its
// earlier refusal, InvalidWhileParked from the command gate. FindHome is not supported.
TEST_CASE("SynScan PulseGuide - refused while a slew or a park runs, which keeps running (#2263)",
          "[synscan][telescope][pulseguiding][motion-owner]") {
    struct Case {
        const char* name;
        std::function<void(alpacacore::TelescopeDriver&)> start;
        int refusal;
    };
    const Case cases[] = {
        {"SlewToCoordinatesAsync", [](alpacacore::TelescopeDriver& d) { d.slew_to_coordinates_async(5.0, 20.0); },
         alpacacore::AlpacaError::InvalidOperation},
        {"Park", [](alpacacore::TelescopeDriver& d) { d.park(); }, alpacacore::AlpacaError::InvalidWhileParked},
    };
    for (const auto& c : cases) {
        INFO(c.name);
        alpacacore::test::FakeTaskClock clock;
        auto st = make_handset(clock);
        st->goto_never_ends.store(true);
        alpacacore::test::FakeMountServer server(st->responder());
        REQUIRE(server.ok());
        auto driver = make_tracking_driver(clock, server.port());

        c.start(*driver);
        REQUIRE(wait_until([&] { return st->goto_seen.load(); }, 5s));
        const int rate_commands = st->command_count('P');
        const int cancels = st->command_count('M');
        for (const int direction : {0, 3}) {
            require_alpaca_error([&] { driver->pulse_guide(direction, 500); }, c.refusal);
        }
        CHECK(st->command_count('P') == rate_commands);
        CHECK(st->command_count('M') == cancels);
        CHECK_FALSE(driver->get_is_pulse_guiding());
        CHECK(driver->get_slewing());
        CHECK(st->goto_seen.load());
        driver->set_connected(false);
    }
}

// The older pulse's own end can queue behind the replacement's turn: the replacement holds its turn across its Dec
// pointing-state read (held in the handset here) while the first pulse's wait runs out. At its turn the old body
// finds it was superseded and sends nothing, so its stop never lands after the replacement's rate.
TEST_CASE("SynScan PulseGuide - an older pulse whose end waits behind the replacement's turn sends nothing (#2263)",
          "[synscan][telescope][pulseguiding][motion-owner]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    auto answer = st->responder();
    auto hold_pointing = std::make_shared<std::atomic<bool>>(false);
    auto pointing = std::make_shared<alpacacore::test::Latch>();
    alpacacore::test::FakeMountServer server([answer, hold_pointing, pointing](const std::string& chunk) {
        if (!chunk.empty() && chunk[0] == 'p' && hold_pointing->exchange(false)) {
            pointing->block();
        }
        return answer(chunk);
    });
    REQUIRE(server.ok());
    auto driver = make_tracking_driver(clock, server.port(), 5000);

    const ParkedPulse first = start_pulse_parked(clock, *driver, 0, 200);  // North: Dec
    const int stops = zero_rate_commands(*st, 17);
    auto turn_waits = std::make_shared<std::atomic<int>>(0);
    alpacacore::vendor::synscan::seams_for_testing(*driver).wire_turn_wait.set([turn_waits] { ++*turn_waits; });
    hold_pointing->store(true);
    auto second = std::async(std::launch::async, [&] { driver->pulse_guide(0, 3000); });
    REQUIRE(pointing->wait_entered());              // the replacement holds its turn inside its `p` read
    clock.advance(std::chrono::milliseconds(250));  // the first pulse's wait ends; its stop queues for the turn
    REQUIRE(wait_until(
        [&] {
            return turn_waits->load() >= 2 ||
                   first.ended.wait_for(std::chrono::milliseconds(0)) == std::future_status::ready;
        },
        5s));
    pointing->release();
    second.get();
    REQUIRE(returned(first));
    alpacacore::vendor::synscan::seams_for_testing(*driver).wire_turn_wait.set({});
    CHECK(zero_rate_commands(*st, 17) == stops);
    CHECK(last_rate_moves(*st, 17));
    CHECK(driver->get_is_pulse_guiding());
    driver->set_connected(false);
}

// An older RA pulse whose end-of-pulse tracking restore failed waits on the clock before it retries. A replacement
// in that wait takes the axis over (its rate replaces the older one, and its own end restores tracking); the older
// body then gives up without touching the replacement's window or marking the axis as possibly moving.
TEST_CASE("SynScan PulseGuide - a replacement takes over from an older pulse whose stop is retrying (#2263)",
          "[synscan][telescope][pulseguiding][motion-owner]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = make_tracking_driver(clock, server.port(), 300);

    const ParkedPulse first = start_pulse_parked(clock, *driver, 3, 200);  // West: RA
    const int tracking_writes = st->command_count('T');
    st->reject_tracking.store(true);  // the pulse end's `T` times out
    clock.advance(std::chrono::milliseconds(250));
    REQUIRE(wait_until([&] { return st->command_count('T') > tracking_writes; }, 5s));
    REQUIRE(clock.wait_for_waiter_thread(first.body, std::chrono::milliseconds(5000)));  // parked before its retry
    st->reject_tracking.store(false);

    const auto replacement = name_next_pulse_body(*driver);
    driver->pulse_guide(3, 3000);
    REQUIRE(returned(first));
    CHECK(driver->get_is_pulse_guiding());
    CHECK_FALSE(driver->get_slewing());
    CHECK(st->command_count('T') == tracking_writes + 1);  // the older body sent no retry
    // The replacement's end restores tracking (its `T`).
    REQUIRE(
        step_pulse_to_end(clock, *driver, replacement, [&] { return st->command_count('T') > tracking_writes + 1; }));
    CHECK(driver->get_tracking());
    driver->set_connected(false);
}

// The older pulse fails all its stop attempts and sits in the wait after the last one. A replacement arms its window
// and releases mutex_ for its rate command; the old wait runs out right then (the handset steps the clock when the
// rate arrives). The old body's failure tail must wait for the turn and find itself superseded: run under mutex_
// alone it cleared the replacement's window (IsPulseGuiding false while the axis moves, decision 0022 rule 2) and
// marked the axis as a runaway (Slewing true after the replacement's clean end). RA, because only its stop (the
// tracking `T`) can fail on the fake: a Dec stop is blind.
TEST_CASE("SynScan PulseGuide - an older pulse whose stop failed leaves the replacement's window alone (#2263)",
          "[synscan][telescope][pulseguiding][motion-owner]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    auto answer = st->responder();
    auto wake_on_rate = std::make_shared<std::atomic<bool>>(false);
    auto rate = std::make_shared<alpacacore::test::Latch>();
    alpacacore::test::FakeTaskClock* const virtual_clock = &clock;
    alpacacore::test::FakeMountServer server([answer, wake_on_rate, rate, virtual_clock](const std::string& chunk) {
        if (is_variable_rate_command(chunk, 16) && !is_zero_rate_command(chunk) && wake_on_rate->exchange(false)) {
            virtual_clock->advance(std::chrono::milliseconds(100));  // the old body's last retry wait runs out
            rate->block();
        }
        return answer(chunk);
    });
    REQUIRE(server.ok());
    auto driver = make_tracking_driver(clock, server.port(), 300);

    const ParkedPulse first = start_pulse_parked(clock, *driver, 3, 200);  // West: RA
    st->reject_tracking.store(true);                                       // every stop attempt's `T` times out
    for (int attempt = 0; attempt < 3; ++attempt) {
        const int before = st->command_count('T');
        clock.advance(std::chrono::milliseconds(attempt == 0 ? 250 : 100));
        REQUIRE(wait_until([&] { return st->command_count('T') > before; }, 5s));
        REQUIRE(clock.wait_for_waiter_thread(first.body, std::chrono::milliseconds(5000)));
    }
    st->reject_tracking.store(false);

    wake_on_rate->store(true);
    const auto replacement = name_next_pulse_body(*driver);
    auto second = std::async(std::launch::async, [&] { driver->pulse_guide(3, 3000); });
    REQUIRE(rate->wait_entered());
    REQUIRE(returned(first));
    rate->release();
    second.get();
    CHECK(driver->get_is_pulse_guiding());
    CHECK_FALSE(driver->get_slewing());

    const int tracking_writes = st->command_count('T');
    // The replacement's end restores tracking (its `T`), whatever the old body did to the window.
    REQUIRE(step_pulse_to_end(clock, *driver, replacement, [&] { return st->command_count('T') > tracking_writes; }));
    CHECK_FALSE(driver->get_slewing());
    CHECK(driver->get_tracking());
    driver->set_connected(false);
}

// #2416, decision 0006 rule 3: a slew or Park supersedes a running pulse and never joins it. The Dec pulse's wait has
// run out and its body is held as it queues for its end-of-pulse wire turn, outside every lock. A join would wait
// for that body. The slew sends the stop the pulse still owed itself, with no turn, before its GOTO: the
// asynchronous slew and the Park return with the body still held, the synchronous slew's stop is on the wire while
// it is. Let go, the superseded body sends nothing, so the axis gets exactly one stop.
TEST_CASE("SynScan PulseGuide - a slew or Park supersedes a running pulse without a join and stops its axis (#2416)",
          "[synscan][telescope][pulseguiding][motion-owner]") {
    enum class Op { SlewToCoordinates, SlewToCoordinatesAsync, Park };
    for (const Op op : {Op::SlewToCoordinates, Op::SlewToCoordinatesAsync, Op::Park}) {
        INFO("op " << static_cast<int>(op));
        alpacacore::test::FakeTaskClock clock;
        auto st = make_handset(clock);
        alpacacore::test::FakeMountServer server(st->responder());
        REQUIRE(server.ok());
        auto driver = make_tracking_driver(clock, server.port());

        const ParkedPulse pulse = start_pulse_parked(clock, *driver, 0, 3000);  // North: Dec
        // Holds the pulse body, and only it, where it queues for its end turn, until `release` (at most 15 s).
        auto release = std::make_shared<std::promise<void>>();
        auto released = release->get_future().share();
        auto held = std::make_shared<std::promise<void>>();
        auto held_once = std::make_shared<std::atomic<bool>>(false);
        const std::thread::id body = pulse.body;
        alpacacore::vendor::synscan::seams_for_testing(*driver).wire_turn_wait.set([body, released, held, held_once] {
            if (std::this_thread::get_id() == body && !held_once->exchange(true)) {
                held->set_value();
                released.wait_for(std::chrono::seconds(15));
            }
        });
        clock.advance(std::chrono::milliseconds(3000));  // the pulse's wait runs out
        REQUIRE(held->get_future().wait_for(std::chrono::seconds(5)) == std::future_status::ready);
        const int stops = zero_rate_commands(*st, 17);
        const int gotos = st->goto_count.load();

        std::atomic<bool> done{false};
        std::atomic<bool> threw{false};
        // The pulse body is held off-clock. Only the paused status poll can be parked now.
        REQUIRE(clock.wait_for_waiters(1, 5s));
        const auto wait_snapshot = clock.waiter_snapshot();
        std::thread initiator([&] {
            try {
                if (op == Op::SlewToCoordinates) {
                    driver->slew_to_coordinates(5.5, 20.0);
                } else if (op == Op::SlewToCoordinatesAsync) {
                    driver->slew_to_coordinates_async(5.5, 20.0);
                } else {
                    driver->park();
                }
            } catch (const alpacacore::AlpacaException&) {
                threw.store(true);
            }
            done.store(true);
        });
        // Past the pulse: returned (asynchronous), or both zero-rate commands of its stop are sent (synchronous).
        const bool past_pulse = op == Op::SlewToCoordinates
                                    ? wait_until([&] { return zero_rate_commands(*st, 17) >= stops + 2; }, 2s)
                                    : wait_until([&] { return done.load(); }, 2s);
        const bool body_still_held = pulse.ended.wait_for(std::chrono::milliseconds(0)) != std::future_status::ready;
        const int stops_while_held = zero_rate_commands(*st, 17);
        release->set_value();
        CHECK(past_pulse);
        CHECK(body_still_held);
        CHECK(stops_while_held == stops + 2);  // one stop (two zero-rate commands), the slew's
        CHECK(returned(pulse));
        CHECK(wait_until([&] { return st->goto_count.load() > gotos; }, 5s));
        CHECK(zero_rate_commands(*st, 17) == stops + 2);  // the superseded body sent no stop of its own
        CHECK_FALSE(driver->get_is_pulse_guiding());
        // The synchronous slew waits for its landing on the clock; the asynchronous ones have returned.
        alpacacore::test::join_stepping(clock, initiator, done, wait_snapshot, 50ms);
        CHECK_FALSE(threw.load());
        alpacacore::vendor::synscan::seams_for_testing(*driver).wire_turn_wait.set({});
        driver->set_connected(false);
    }
}

// #2416: a slew start the slot refuses after the initiator stopped a superseded RA pulse puts handset tracking back.
// The RA pulse rate replaced tracking on the handset, and the superseded body sends no restore, so the refusal's
// stop restores the mode, as for a body in flight.
TEST_CASE("SynScan PulseGuide - a refused slew start after superseding an RA pulse restores handset tracking (#2416)",
          "[synscan][telescope][pulseguiding][motion-owner]") {
    enum class Op { SlewToCoordinatesAsync, Park };
    for (const Op op : {Op::SlewToCoordinatesAsync, Op::Park}) {
        INFO("op " << static_cast<int>(op));
        alpacacore::test::FakeTaskClock clock;
        auto st = make_handset(clock);
        alpacacore::test::FakeMountServer server(st->responder());
        REQUIRE(server.ok());
        auto driver = make_tracking_driver(clock, server.port());
        const int mode = st->tracking_mode.load();
        REQUIRE(mode > 0);

        start_pulse_parked(clock, *driver, 3, 3000);  // West: RA
        REQUIRE(st->tracking_mode.load() == 0);       // the pulse rate replaced tracking on the handset
        alpacacore::vendor::synscan::seams_for_testing(*driver).slew_spawn.set(
            [](std::function<void()>) -> std::thread {
                throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
            });
        // The refusal's stop is verified on the task clock (#2412): stepped.
        require_alpaca_error(
            [&] {
                alpacacore::test::call_stepping(clock, [&] {
                    if (op == Op::SlewToCoordinatesAsync) {
                        driver->slew_to_coordinates_async(5.5, 20.0);
                    } else {
                        driver->park();
                    }
                });
            },
            alpacacore::AlpacaError::DriverException);
        CHECK(st->tracking_mode.load() == mode);
        CHECK_FALSE(driver->get_is_pulse_guiding());
        alpacacore::vendor::synscan::seams_for_testing(*driver).slew_spawn.set(nullptr);
        driver->set_connected(false);
    }
}

// #2412: a GOTO the handset still reports in progress after the 120 s slew deadline made the wait throw and send no
// stop, so the mount kept driving after the client was told the slew failed. The deadline now stops the mount (cancel
// GOTO, both axes to rate 0, the tracking restore) and keeps the error for Slewing until the next motion command or a
// reconnect; a stop that fails says the mount may still be moving.
namespace {
constexpr auto kSlewDeadline = std::chrono::seconds(120);  // the driver's kSlewTimeout
constexpr auto kParkDeadline = std::chrono::seconds(300);  // util::park_time_budget() (#2824)

// Steps virtual time in 1 s steps until `pred` holds, for at most `budget` of virtual time.
bool advance_virtual_until(alpacacore::test::FakeTaskClock& clock, const std::function<bool()>& pred,
                           std::chrono::seconds budget = std::chrono::seconds(200)) {
    return advance_until(clock, pred, std::chrono::seconds(1), static_cast<int>(budget.count()));
}

// A GOTO reports itself in progress until a cancel (M) ends it (goto_never_ends), so the driver's wait times out.
std::unique_ptr<alpacacore::TelescopeDriver> connect_with_hanging_goto(FakeSynScanHandset& st,
                                                                       alpacacore::test::FakeMountServer& server,
                                                                       alpacacore::test::FakeTaskClock& clock) {
    st.goto_never_ends.store(true);
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    REQUIRE(driver->get_tracking());
    return driver;
}
}  // namespace

TEST_CASE("SynScan async - a GOTO past its deadline stops the mount and keeps the timeout for Slewing (#2412)",
          "[synscan][telescope][async][slewfailure][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    alpacacore::test::CountedBodies slew_bodies;  // the timed-out GOTO body keeps its error before it returns (#4039)
    auto driver = connect_with_hanging_goto(*st, server, clock);
    alpacacore::vendor::synscan::seams_for_testing(*driver).slew_spawn.set(slew_bodies.factory());
    const int tracking_writes_before = st->command_count('T');

    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(5.5, 20.0));
    REQUIRE(wait_until([&] { return st->goto_count.load() > 0; }, 5s));
    // 1 s steps to just short of the deadline, then 50 ms steps: the deadline's stop is verified (#2412), and its
    // reads must land inside its rounds.
    const auto started = clock.now();
    REQUIRE(
        advance_virtual_until(clock, [&] { return clock.now() - started >= kSlewDeadline - std::chrono::seconds(2); }));
    REQUIRE(advance_until(
        clock, [&] { return read_slewing(*driver) != SlewingRead::True; }, std::chrono::milliseconds(50), 400));

    std::string message;
    REQUIRE(read_slewing(*driver, &message) == SlewingRead::Threw);
    // The kept text itself: the async body passes the deadline's error on, it does not re-record it as a dispatch
    // failure (which would also clear Slewing behind a stop that failed).
    CHECK(message == "Slew timed out after 120 s; the mount was stopped");
    CHECK(st->command_count('M') >= 1);  // the GOTO was cancelled on the wire
    CHECK_FALSE(st->goto_in_progress());
    CHECK(st->command_count('T') == tracking_writes_before + 1);  // the RA stop's tracking restore
    CHECK(driver->get_tracking());
    CHECK(read_slewing(*driver) == SlewingRead::Threw);  // kept, not one-shot
    REQUIRE(slew_bodies.ended());

    // The next motion command clears it.
    REQUIRE_NOTHROW(driver->abort_slew());
    CHECK(read_slewing(*driver) == SlewingRead::False);
    driver->set_connected(false);
}

TEST_CASE("SynScan SlewToCoordinates - a blocking GOTO past its deadline stops the mount and keeps the error (#2412)",
          "[synscan][telescope][slewfailure][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = connect_with_hanging_goto(*st, server, clock);

    std::atomic<bool> done{false};
    std::string thrown;
    int thrown_code = 0;
    std::thread caller([&] {
        try {
            driver->slew_to_coordinates(5.5, 20.0);
        } catch (const alpacacore::AlpacaException& ex) {
            thrown = ex.what();
            thrown_code = ex.error_code();
        }
        done.store(true);
    });
    const bool began = wait_until([&] { return st->goto_count.load() > 0 || done.load(); }, 5s);
    // 1 s steps to just short of the deadline, then 50 ms steps for the verified stop's reads (#2412).
    const auto started = clock.now();
    const bool finished =
        began &&
        advance_virtual_until(
            clock, [&] { return done.load() || clock.now() - started >= kSlewDeadline - std::chrono::seconds(2); }) &&
        advance_until(clock, [&] { return done.load(); }, std::chrono::milliseconds(50), 400);
    while (!done.load()) {
        clock.advance(std::chrono::hours(1));  // release a hung caller so the thread can join
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    caller.join();
    REQUIRE(finished);
    CHECK(thrown_code == alpacacore::AlpacaError::DriverException);
    CHECK(thrown.find("Slew timed out") != std::string::npos);
    CHECK(thrown.find("the mount was stopped") != std::string::npos);
    CHECK(st->command_count('M') >= 1);
    CHECK_FALSE(st->goto_in_progress());

    // Slewing raises the kept error rather than reading true (or false) behind the blocking caller's error.
    std::string message;
    CHECK(read_slewing(*driver, &message) == SlewingRead::Threw);
    CHECK(message == thrown);

    // A reconnect clears it.
    driver->set_connected(false);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    CHECK(read_slewing(*driver) == SlewingRead::False);
    driver->set_connected(false);
}

TEST_CASE("SynScan async - a deadline stop over a lost link answers NotConnected (#2412)",
          "[synscan][telescope][async][slewfailure][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = connect_with_hanging_goto(*st, server, clock);

    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(5.5, 20.0));
    REQUIRE(wait_until([&] { return st->goto_count.load() > 0; }, 5s));
    const auto started = clock.now();
    // Up to just short of the deadline, then the link goes: the status reads that follow fail. The SynScan stops are
    // blind sends, so only a dead link can fail them. Over TCP the hangup is a lost link at once (decision 0009
    // rule 2a, #2718): the first read that meets it releases the socket, the deadline body finds the link gone and
    // there is no kept "the mount may still be moving" text to read back (a stop that fails on a link that stays up
    // cannot be built over TCP). Slewing and every later getter answer NotConnected.
    REQUIRE(
        advance_virtual_until(clock, [&] { return clock.now() - started >= kSlewDeadline - std::chrono::seconds(3); }));
    REQUIRE(read_slewing(*driver) == SlewingRead::True);
    REQUIRE(server.drop_connections());
    REQUIRE(advance_virtual_until(
        clock, [&] { return read_slewing(*driver) != SlewingRead::True; }, std::chrono::seconds(30)));
    CHECK(read_slewing(*driver) == SlewingRead::ThrewOther);
    CHECK_FALSE(driver->get_connected());
    require_alpaca_error([&] { static_cast<void>(driver->get_slewing()); }, alpacacore::AlpacaError::NotConnected);
    driver->set_connected(false);
}

// #2412 (#2396 AB-9): the MoveAxis cap. A MoveAxis that no new non-zero MoveAxis renews within 60 s is stopped by
// the driver on its own slot (no client needs to poll), and Slewing raises it until the next motion command or a
// reconnect. The status poll is paused, so the cap body is the only thing on the task clock.
namespace {

namespace sc_bound = alpacacore::vendor::synscan;

struct MoveAxisBoundRig {
    alpacacore::test::FakeTaskClock clock;
    std::shared_ptr<FakeSynScanHandset> st = make_handset(clock);
    alpacacore::test::FakeMountServer server{st->responder()};
    std::unique_ptr<alpacacore::TelescopeDriver> driver;
    std::atomic<int> infos{0};
    std::atomic<int> warns{0};
    alpacacore::logging::LogSink previous_sink = alpacacore::logging::get_log_sink();
    std::atomic<std::thread::id> bound_thread{};  // the cap body spawned last
    std::atomic<int> bound_spawns{0};

    // `model_id` is the handset's `m` reply, set before the connect: 50 equatorial, 160 an AZ GOTO (AltAz).
    explicit MoveAxisBoundRig(unsigned char model_id = 50) {
        st->model_id.store(model_id);
        alpacacore::logging::set_log_sink(
            [this](alpacacore::logging::LogLevel level, std::string_view component, std::string_view message) {
                // The driver's own lines, and the guard's note that a stop could not be sent.
                const bool driver_line =
                    component == "SynScan" && message.find("MoveAxis on axis") != std::string_view::npos;
                if (!driver_line && component != "MotionGuards") return;
                if (level == alpacacore::logging::LogLevel::Info) ++infos;
                if (level == alpacacore::logging::LogLevel::Warn || level == alpacacore::logging::LogLevel::Error) {
                    ++warns;
                }
            });
        REQUIRE(server.ok());
        driver = make_driver(server.port(), clock);
        REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
        sc_bound::set_status_poll_paused_for_testing(*driver, true);
        // Names the cap body's thread, so start_move() waits for that body (not any waiter) to park.
        sc_bound::seams_for_testing(*driver).move_axis_cap_spawn.set([this](std::function<void()> body) {
            std::thread thread(std::move(body));
            bound_thread.store(thread.get_id());
            ++bound_spawns;
            return thread;
        });
    }
    ~MoveAxisBoundRig() {
        st->silent.store(false);
        driver->set_connected(false);
        alpacacore::logging::set_log_sink(previous_sink);
    }
    MoveAxisBoundRig(const MoveAxisBoundRig&) = delete;
    MoveAxisBoundRig& operator=(const MoveAxisBoundRig&) = delete;

    // Starts a MoveAxis and waits until the bound body's own thread is parked on the clock. Not wait_for_waiters(): the
    // paused status poll parks and wakes on the same clock, so a count can be met before the bound body waits, and a
    // step that lands between its read of the clock and its wait moves its deadline.
    void start_move(int axis) {
        const int spawned = bound_spawns.load();
        REQUIRE_NOTHROW(driver->move_axis(axis, 1.0));
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
        while (bound_spawns.load() == spawned && std::chrono::steady_clock::now() < deadline) {
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
        }
        REQUIRE(clock.wait_for_waiter_thread(bound_thread.load(), std::chrono::seconds(5)));
    }

    // In 250 ms steps, polling the handset after each one: the status poll is paused, and a frame older than the
    // snapshot bound would read as a lost link. Steps that short let the bound's verified stop (#2412) read inside
    // its rounds.
    void advance(std::chrono::milliseconds by) {
        const auto step = std::chrono::milliseconds(250);
        for (auto left = by; left.count() > 0; left -= step) {
            clock.advance(step);
            REQUIRE(clock.wait_for_woken_settled(std::chrono::seconds(10)));
            sc_bound::poll_status_now_for_testing(*driver);
        }
    }
    // Zero-rate variable-rate commands; one axis stop sends kStopCommands of them.
    int stops(int device) {
        const auto commands = st->command_snapshot();
        return static_cast<int>(std::count_if(commands.begin(), commands.end(), [device](const std::string& c) {
            return is_variable_rate_command(c, device) && is_zero_rate_command(c);
        }));
    }
    // Runs `fn` on its own thread and steps the clock 50 ms only while that thread waits on it, polling after each
    // step as advance() does. call_stepping() steps blind: on a slow runner it moves virtual time while `fn` is on the
    // wire, so a verified stop's rounds run out before its reads land and the paused frame passes the loss bound.
    void call_parked(const std::function<void()>& fn) {
        std::atomic<bool> done{false};
        std::exception_ptr error;
        std::thread caller([&] {
            try {
                fn();
            } catch (...) {
                error = std::current_exception();
            }
            done.store(true);
        });
        const auto id = caller.get_id();
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(60);
        while (!done.load() && std::chrono::steady_clock::now() < deadline) {
            if (!clock.wait_for_waiter_thread(id, std::chrono::milliseconds(10))) continue;
            clock.advance(std::chrono::milliseconds(50));
            clock.wait_for_woken_settled(std::chrono::seconds(10));
            sc_bound::poll_status_now_for_testing(*driver);
        }
        const bool returned = done.load();
        while (!done.load()) {  // never leave the caller parked: wake it until it returns
            clock.advance(std::chrono::hours(1));
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
        caller.join();
        REQUIRE(returned);
        if (error) std::rethrow_exception(error);
    }
    int starts(int device) {
        const auto commands = st->command_snapshot();
        return static_cast<int>(std::count_if(commands.begin(), commands.end(), [device](const std::string& c) {
            return is_variable_rate_command(c, device) && !is_zero_rate_command(c);
        }));
    }
};

constexpr int kStopCommands = 2;  // the wrapper's stop: direction 6 and 7 at rate 0
constexpr int kRaMotor = 16;
constexpr int kDecMotor = 17;

}  // namespace

TEST_CASE("SynScan MoveAxis - a MoveAxis not renewed for 60 s is stopped and Slewing raises it",
          "[synscan][telescope][goto-safety]") {
    const int axis = GENERATE(0, 1);
    const int motor = axis == 0 ? kRaMotor : kDecMotor;
    MoveAxisBoundRig rig;
    rig.start_move(axis);
    rig.advance(std::chrono::seconds(59));
    CHECK(rig.stops(motor) == 0);
    CHECK(read_slewing(*rig.driver) == SlewingRead::True);

    rig.advance(std::chrono::seconds(2));
    CHECK(rig.stops(motor) == kStopCommands);
    std::string message;
    CHECK(read_slewing(*rig.driver, &message) == SlewingRead::Threw);
    CHECK(message.find("ran 60 s, the longest allowed; the driver stopped it") != std::string::npos);
    CHECK(rig.infos.load() == 1);  // a client can cause it: INFO, never WARN (decision 0007 rule 9)
    CHECK(rig.warns.load() == 0);
    rig.advance(std::chrono::seconds(60));
    CHECK(rig.stops(motor) == kStopCommands);  // acted once: nothing more is sent for this move

    // The next motion command clears it.
    REQUIRE_NOTHROW(rig.driver->move_axis(axis, 0.0));
    CHECK(read_slewing(*rig.driver) == SlewingRead::False);
}

// #2642: a configured cap stops a MoveAxis at its own time, not at the 60 s default.
TEST_CASE("SynScan MoveAxis - a configured 20 s cap stops a MoveAxis at 20 s, not 60 s",
          "[synscan][telescope][goto-safety][motion-limits]") {
    MoveAxisBoundRig rig;
    rig.driver->set_move_axis_time_limit(std::chrono::seconds(20));
    rig.start_move(0);
    rig.advance(std::chrono::seconds(19));
    CHECK(rig.stops(kRaMotor) == 0);
    CHECK(read_slewing(*rig.driver) == SlewingRead::True);
    rig.advance(std::chrono::seconds(2));
    CHECK(rig.stops(kRaMotor) == kStopCommands);
    std::string message;
    CHECK(read_slewing(*rig.driver, &message) == SlewingRead::Threw);
    CHECK(message.find("ran 20 s, the longest allowed; the driver stopped it") != std::string::npos);
}

// #2856: the cap's stop ends the MoveAxis in the lease book, so a later slew no route started gets the configured
// silence interval.
TEST_CASE("SynScan MoveAxis - a 60 s bound stop ends that MoveAxis in the lease book",
          "[synscan][telescope][goto-safety][move-axis-lease]") {
    MoveAxisBoundRig rig;
    auto& book = rig.driver->move_axis_leases();
    rig.start_move(1);
    book.note_move_axis("client-1", 1, 1.0, std::chrono::steady_clock::now(), book.generation());
    rig.advance(std::chrono::seconds(59));
    CHECK(book.move_axis_running());
    rig.advance(std::chrono::seconds(2));
    REQUIRE(read_slewing(*rig.driver) == SlewingRead::Threw);  // the cap's verified stop was kept
    CHECK_FALSE(book.move_axis_running());
}

// #2412: a rate command that threw may still have reached the handset, which then moves the axis. The driver cannot
// know, so it fails closed on a link that stays up. Over TCP the write that fails on a socket the peer closed is a
// lost link at once (decision 0009 rule 2a, #2718), so the premise of a bound watching the axis over a live link
// cannot arise: the start is refused as NotConnected, the link is gone and no bound body is spawned for the axis
// (the link's loss ends any motion bound).
TEST_CASE("SynScan MoveAxis - a start over a lost link spawns no bound", "[synscan][telescope][goto-safety]") {
    MoveAxisBoundRig rig;
    REQUIRE(rig.server.drop_connections());
    // RA: an RA start reads the tracking mode first, and that read fails before any rate command is sent. (A Dec
    // start reads it too since #3224, but keeps going when the read fails, so it fails at the rate command.)
    require_alpaca_error([&] { rig.driver->move_axis(0, 1.0); }, alpacacore::AlpacaError::NotConnected);
    CHECK_FALSE(rig.driver->get_connected());
    require_alpaca_error([&] { static_cast<void>(rig.driver->get_slewing()); }, alpacacore::AlpacaError::NotConnected);
    CHECK(rig.bound_spawns.load() == 0);
    rig.advance(std::chrono::seconds(65));
    CHECK(rig.warns.load() == 0);  // no bound ran: nothing could be sent over the lost link
}

// A stop the handset answered is known to have landed: only its tracking restore failed. The axis is not put back
// under the bound (no Slewing true, no "ran 60 s" error later for a move the client already stopped).
TEST_CASE("SynScan MoveAxis - a stop whose tracking restore failed is not bounded",
          "[synscan][telescope][goto-safety]") {
    MoveAxisBoundRig rig;
    REQUIRE_NOTHROW(rig.driver->set_tracking(true));
    rig.start_move(0);
    rig.st->reject_tracking.store(true);  // the `T` restore after the stop times out on a live link
    CHECK_THROWS_AS(rig.driver->move_axis(0, 0.0), alpacacore::AlpacaException);
    rig.st->reject_tracking.store(false);
    CHECK(rig.stops(kRaMotor) == kStopCommands);  // the client's stop went out and was answered
    rig.advance(std::chrono::seconds(61));
    CHECK(rig.stops(kRaMotor) == kStopCommands);  // the bound sent no stop of its own
    CHECK(rig.infos.load() == 0);
    CHECK(rig.warns.load() == 0);
}

// The same for a stop: MoveAxis(axis, 0) that threw may not have stopped the axis. Over TCP the failed write is a
// lost link at once (decision 0009 rule 2a, #2718), so the call throws NotConnected, the link is gone and the cap's
// own stop is never attempted over it (the bound that outlives a failed stop is the one in "a bound stop that fails
// is not retried", where the cap's own write finds the dropped link).
TEST_CASE("SynScan MoveAxis - a stop over a lost link spawns no bound", "[synscan][telescope][goto-safety]") {
    MoveAxisBoundRig rig;
    rig.start_move(1);
    rig.advance(std::chrono::seconds(30));
    REQUIRE(rig.server.drop_connections());
    require_alpaca_error([&] { rig.driver->move_axis(1, 0.0); }, alpacacore::AlpacaError::NotConnected);
    CHECK_FALSE(rig.driver->get_connected());
    rig.advance(std::chrono::seconds(65));
    require_alpaca_error([&] { static_cast<void>(rig.driver->get_slewing()); }, alpacacore::AlpacaError::NotConnected);
    CHECK(rig.warns.load() == 0);  // no cap stop is sent over the lost link
}

TEST_CASE("SynScan MoveAxis - each non-zero MoveAxis restarts the 60 s bound", "[synscan][telescope][goto-safety]") {
    MoveAxisBoundRig rig;
    rig.start_move(0);
    rig.advance(std::chrono::seconds(40));
    // Renewed at 40 s. The renewal spawns a new cap body: wait until it is parked on the clock, or a step can land
    // between its read of the clock and its wait and move its 100 s deadline later, so the verified stop outruns the
    // steps left below.
    rig.start_move(0);
    rig.advance(std::chrono::seconds(40));  // 80 s from the first, 40 s from the renewal
    CHECK(rig.stops(kRaMotor) == 0);
    CHECK(read_slewing(*rig.driver) == SlewingRead::True);
    rig.advance(std::chrono::seconds(21));
    CHECK(rig.stops(kRaMotor) == kStopCommands);
    CHECK(read_slewing(*rig.driver) == SlewingRead::Threw);
}

TEST_CASE("SynScan MoveAxis - a bound stop that fails is not retried and sends no start",
          "[synscan][telescope][goto-safety]") {
    MoveAxisBoundRig rig;
    rig.start_move(0);
    const int starts = rig.starts(kRaMotor);
    REQUIRE(rig.server.drop_connections());  // the stop's write meets a dropped link
    rig.advance(std::chrono::seconds(65));
    require_alpaca_error([&] { (void)rig.driver->get_slewing(); }, alpacacore::AlpacaError::NotConnected);
    CHECK(rig.warns.load() == 4);  // 3 stops that could not be sent are device failures, then the kept failure
    CHECK(rig.infos.load() == 0);
    const int requests = rig.st->requests.load();
    rig.advance(std::chrono::seconds(120));
    CHECK(rig.st->requests.load() == requests);  // nothing more was sent
    CHECK(rig.starts(kRaMotor) == starts);
}

TEST_CASE("SynScan MoveAxis - a bound failure does not outlive a reconnect", "[synscan][telescope][goto-safety]") {
    MoveAxisBoundRig rig;
    rig.start_move(0);
    rig.advance(std::chrono::seconds(61));
    REQUIRE(read_slewing(*rig.driver) == SlewingRead::Threw);
    rig.driver->set_connected(false);
    REQUIRE(alpacacore::test::settle_connected(*rig.driver, true, std::chrono::seconds(10)));
    CHECK(read_slewing(*rig.driver) == SlewingRead::False);
}

// #2412: site, time and Sync writes change the handset's limit and pointing maths, so they are refused while motion
// the driver started is under way, with nothing sent.
TEST_CASE("SynScan - site, time and Sync writes are refused while the mount moves",
          "[synscan][telescope][goto-safety]") {
    const bool goto_motion = GENERATE(false, true);
    // AbortSlew's stop check publishes Slewing false before it ends (#4039).
    alpacacore::test::CountedBodies slew_bodies;
    MoveAxisBoundRig rig;
    sc_bound::seams_for_testing(*rig.driver).slew_spawn.set(slew_bodies.factory());
    if (goto_motion) {
        rig.st->goto_never_ends.store(true);  // the GOTO body keeps waiting on it
        REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(5.5, 20.0));
        REQUIRE(wait_until([&] { return rig.st->goto_count.load() == 1; }, 5s));
    } else {
        rig.start_move(0);
    }
    // Only the write commands are counted: a GOTO body or the MoveAxis cap may still exchange status reads meanwhile.
    const auto writes = [&] {
        return rig.st->command_count('W') + rig.st->command_count('H') + rig.st->command_count('s') +
               rig.st->command_count('S');
    };
    const int writes_before = writes();
    require_alpaca_error([&] { rig.driver->set_site_latitude(10.0); }, alpacacore::AlpacaError::InvalidOperation);
    require_alpaca_error([&] { rig.driver->set_site_longitude(10.0); }, alpacacore::AlpacaError::InvalidOperation);
    require_alpaca_error([&] { rig.driver->set_utc_date(std::chrono::system_clock::now()); },
                         alpacacore::AlpacaError::InvalidOperation);
    require_alpaca_error([&] { rig.driver->sync_to_coordinates(5.5, 20.0); },
                         alpacacore::AlpacaError::InvalidOperation);
    CHECK(writes() == writes_before);

    // AbortSlew verifies its stop on the task clock (#2412), after it returns (#3202).
    REQUIRE_NOTHROW(alpacacore::test::abort_slew_stepping(rig.clock, *rig.driver));
    REQUIRE(slew_bodies.ended());
    // The status poll is paused, and AbortSlew's verify rounds still move the clock: one poll refreshes the held frame
    // before the getters read it.
    sc_bound::poll_status_now_for_testing(*rig.driver);
    CHECK_NOTHROW(rig.driver->set_site_latitude(10.0));
    CHECK_NOTHROW(rig.driver->set_utc_date(std::chrono::system_clock::now()));
    // Where the mount points: a Sync is bounded to 5 deg from it (#2412).
    const double ra = rig.driver->get_right_ascension();
    const double dec = rig.driver->get_declination();
    CHECK_NOTHROW(rig.driver->sync_to_coordinates(ra, dec));
}

// A GOTO body that has failed leaves no driver-side motion state, but it has not returned yet: the live body alone
// refuses a site or time write (the exit seam holds it there).
TEST_CASE("SynScan - site and time writes are refused while a failed GOTO body has not yet returned",
          "[synscan][telescope][goto-safety]") {
    std::promise<void> release;  // declared first: it outlives the driver the hook below is set on
    std::atomic<bool> in_exit{false};
    MoveAxisBoundRig rig;
    struct ReleaseOnExit {
        std::promise<void>& release;
        alpacacore::TelescopeDriver& driver;
        ~ReleaseOnExit() {
            release.set_value();
            sc_bound::seams_for_testing(driver).slew_body_exit.set({});
        }
    } release_on_exit{release, *rig.driver};
    // Held for as long as the case needs: the checks below run in real time on a loaded runner.
    sc_bound::seams_for_testing(*rig.driver).slew_body_exit.set([&, gate = release.get_future().share()] {
        in_exit.store(true);
        gate.wait_for(std::chrono::seconds(30));
    });
    rig.st->reject_goto.store(true);  // the body fails at once: no GOTO is on, and its slot has not returned
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(5.5, 20.0));
    REQUIRE(wait_until([&] { return in_exit.load(); }, 5s));
    const std::size_t sent = rig.st->command_snapshot().size();
    require_alpaca_error([&] { rig.driver->set_site_latitude(10.0); }, alpacacore::AlpacaError::InvalidOperation);
    require_alpaca_error([&] { rig.driver->set_utc_date(std::chrono::system_clock::now()); },
                         alpacacore::AlpacaError::InvalidOperation);
    const auto after = rig.st->command_snapshot();
    for (std::size_t i = sent; i < after.size(); ++i) {
        INFO("command " << after[i]);
        CHECK(std::string("WH").find(after[i][0]) == std::string::npos);
    }
}

// A Tracking write made during an RA MoveAxis is the mode the bound's stop restores.
TEST_CASE("SynScan MoveAxis - a Tracking write made during an RA jog is what the cap stop restores",
          "[synscan][telescope][goto-safety]") {
    MoveAxisBoundRig rig;
    rig.st->tracking_mode.store(1);
    rig.start_move(0);
    REQUIRE_NOTHROW(rig.driver->set_tracking(true));
    CHECK(rig.st->tracking_mode.load() == 2);
    rig.advance(std::chrono::seconds(61));
    CHECK(rig.st->tracking_mode.load() == 2);  // the cap's rate-0 stop zeroes it, the restore writes the 2 back
}

// The cap has sent its RA stop and tried to restore tracking. Its verification is still waiting for
// the next position sample when the client's write lands. Completion must keep that newer mode.
TEST_CASE("SynScan MoveAxis - a Tracking write during cap verification wins (#4215)",
          "[synscan][telescope][goto-safety][4215]") {
    const bool tracking = GENERATE(false, true);
    MoveAxisBoundRig rig;
    rig.start_move(0);
    rig.st->reject_tracking.store(tracking);  // turn on after a failed restore, off after a successful one
    rig.advance(std::chrono::seconds(60));
    REQUIRE(rig.stops(kRaMotor) == kStopCommands);
    REQUIRE(read_slewing(*rig.driver) == SlewingRead::True);
    REQUIRE(rig.driver->get_tracking() != tracking);

    rig.st->reject_tracking.store(false);
    rig.driver->set_tracking(tracking);
    rig.advance(std::chrono::seconds(1));
    REQUIRE(read_slewing(*rig.driver) == SlewingRead::Threw);
    CHECK(rig.driver->get_tracking() == tracking);
    rig.driver->move_axis(0, 0.0);
    CHECK(rig.st->tracking_mode.load() == (tracking ? 2 : 0));
}

// The turn's own check, at the moment the write is due: the wrapper stays open, so only the
// write's connection check keeps it from the other driver's mount.
TEST_CASE("SynScan - a Tracking or site write is refused when its driver disconnects before the write's turn",
          "[synscan][telescope][goto-safety]") {
    const bool site = GENERATE(false, true);
    alpacacore::test::FakeTaskClock clock;
    auto first = make_handset(clock);
    auto second = make_handset(clock);
    alpacacore::test::FakeMountServer first_server{first->responder()};
    alpacacore::test::FakeMountServer second_server{second->responder()};
    REQUIRE(first_server.ok());
    REQUIRE(second_server.ok());
    auto driver = make_driver(first_server.port(), clock);
    auto other = make_driver(second_server.port(), clock);
    struct Cleanup {
        alpacacore::TelescopeDriver& driver;
        alpacacore::TelescopeDriver& other;
        ~Cleanup() {
            sc_bound::seams_for_testing(driver).wire_turn_wait.set(nullptr);
            other.set_connected(false);
            driver.set_connected(false);
        }
    } cleanup{*driver, *other};
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    sc_bound::set_status_poll_paused_for_testing(*driver, true);
    std::atomic<bool> fired{false};
    std::atomic<int> writes_to_other{-1};
    sc_bound::seams_for_testing(*driver).wire_turn_wait.set([&] {
        if (fired.exchange(true)) return;
        driver->set_connected(false);
        other->set_connected(true);
        sc_bound::set_status_poll_paused_for_testing(*other, true);
        writes_to_other.store(static_cast<int>(second->command_snapshot().size()));
    });
    if (site) {
        require_alpaca_error([&] { driver->set_site_latitude(10.0); }, alpacacore::AlpacaError::NotConnected);
    } else {
        require_alpaca_error([&] { driver->set_tracking(true); }, alpacacore::AlpacaError::NotConnected);
    }
    REQUIRE(fired.load());
    REQUIRE(other->get_connected());
    CHECK(second->command_snapshot().size() == static_cast<std::size_t>(writes_to_other.load()));  // nothing was sent
}

// A link that is lost while the `H` is on the wire makes the UTCDate write report NotConnected.
TEST_CASE("SynScan - a UTCDate write whose link is lost during the H exchange reports NotConnected",
          "[synscan][telescope][goto-safety]") {
    MoveAxisBoundRig rig;
    rig.st->gate_h_ms.store(400);
    std::atomic<bool> threw_not_connected{false};
    std::thread writer([&] {
        try {
            rig.driver->set_utc_date(std::chrono::system_clock::now());
        } catch (const alpacacore::AlpacaException& e) {
            threw_not_connected.store(e.error_code() == alpacacore::AlpacaError::NotConnected);
        }
    });
    const bool held = wait_until([&] { return rig.st->gate_h_entered.load() != 0; }, 5s);
    CHECK(held);
    // The paused poll's frame goes stale, and serving it latches the loss.
    rig.clock.advance(alpacacore::util::kLinkStalenessBound + std::chrono::seconds(1));
    CHECK_THROWS(rig.driver->get_altitude());
    const bool lost = !rig.driver->get_connected();
    writer.join();
    CHECK(lost);
    CHECK(threw_not_connected.load());
}

// #2586 (the maintainer ruled on 2026-11-22): AbortSlew cancels the GOTO or Park body and does not join it. Once
// AbortSlew's stop check has verified the stop (#3202), Slewing reads false and nothing moves, so the site, time and
// Sync writes are accepted while that body is still winding down; the body sends nothing more. The exit seam holds the
// cancelled body just before the slot counts it as returned, so the writes land inside that window every run.
TEST_CASE("SynScan - site, time and Sync writes are accepted after AbortSlew while the cancelled body winds down",
          "[synscan][telescope][goto-safety]") {
    const bool park = GENERATE(false, true);
    INFO((park ? "Park" : "GOTO"));
    alpacacore::test::Latch held;  // declared first: it outlives the driver the hook below is set on
    alpacacore::test::CountedBodies slew_bodies;  // the GOTO/Park body is held; AbortSlew's stop check must end (#4039)
    MoveAxisBoundRig rig;
    rig.st->log_status_reads.store(false);
    sc_bound::seams_for_testing(*rig.driver).slew_spawn.set(slew_bodies.factory());
    // Only the first body to exit is held: the cancelled GOTO or Park body. AbortSlew's stop check (#3202) runs on the
    // slew slot too and ends once it has published.
    const auto first_exit = std::make_shared<std::atomic<bool>>(true);
    sc_bound::seams_for_testing(*rig.driver).slew_body_exit.set([&held, first_exit] {
        if (first_exit->exchange(false)) held.block();
    });
    rig.st->goto_never_ends.store(true);  // the body keeps waiting for the GOTO to end
    if (park) {
        REQUIRE_NOTHROW(rig.driver->park());
    } else {
        REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(5.5, 20.0));
    }
    REQUIRE(wait_until([&] { return rig.st->goto_count.load() == 1; }, 5s));

    // AbortSlew verifies its stop on the task clock (#2412).
    REQUIRE_NOTHROW(alpacacore::test::abort_slew_stepping(rig.clock, *rig.driver));
    sc_bound::poll_status_now_for_testing(*rig.driver);  // refresh the paused poll's frame, as in the case above
    REQUIRE(held.wait_entered());  // the cancelled body is held; the slot still counts it as running
    REQUIRE(slew_bodies.live_is(1));  // only the held body remains: the stop check has returned
    CHECK_FALSE(rig.driver->get_slewing());
    const std::size_t sent_before_writes = rig.st->command_snapshot().size();
    CHECK_NOTHROW(rig.driver->set_site_latitude(10.0));
    CHECK_NOTHROW(rig.driver->set_site_longitude(10.0));
    CHECK_NOTHROW(rig.driver->set_utc_date(std::chrono::system_clock::now()));
    // Where the mount points: a Sync is bounded to 5 deg from it (#2412).
    const double ra = rig.driver->get_right_ascension();
    const double dec = rig.driver->get_declination();
    CHECK_NOTHROW(rig.driver->sync_to_coordinates(ra, dec));
    CHECK(slew_bodies.live() == 1);  // every write above ran while the body was still winding down

    // The writes' own commands only (`W`, `H`, `s`): nothing from the body, and no motion command.
    const auto after_writes = rig.st->command_snapshot();
    for (std::size_t i = sent_before_writes; i < after_writes.size(); ++i) {
        INFO("command " << after_writes[i]);
        CHECK(std::string("WHs").find(after_writes[i][0]) != std::string::npos);
    }
    held.release();
    REQUIRE(slew_bodies.ended());
    CHECK(rig.st->command_snapshot().size() == after_writes.size());  // its tail sent nothing either
    CHECK(rig.st->goto_count.load() == 1);
    sc_bound::seams_for_testing(*rig.driver).slew_body_exit.set({});
}

// The second check of a site or UTCDate write runs at the write's own wire turn: a MoveAxis that set its flags while
// the write waited for its turn (queued behind it) is refused against, and the write sends nothing.
TEST_CASE("SynScan - a site or time write is refused at its wire turn by a MoveAxis queued meanwhile",
          "[synscan][telescope][goto-safety]") {
    const bool utc = GENERATE(false, true);
    MoveAxisBoundRig rig;
    std::promise<void> move_queued;
    std::atomic<int> hook_calls{0};
    std::atomic<bool> queued_in_time{false};  // set on the driver's thread; checked here (no REQUIRE off-thread)
    std::thread mover;
    struct ClearHook {
        alpacacore::TelescopeDriver& driver;
        std::thread& mover;
        ~ClearHook() {
            sc_bound::seams_for_testing(driver).wire_turn_wait.set(nullptr);
            if (mover.joinable()) mover.join();
        }
    } clear_hook{*rig.driver, mover};
    sc_bound::seams_for_testing(*rig.driver).wire_turn_wait.set([&] {
        const int call = hook_calls.fetch_add(1);
        if (call == 0) {
            // The write's turn wait: start a MoveAxis, and wait until it waits for its own turn behind the write, its
            // flags already set.
            mover = std::thread([&] { (void)rig.driver->move_axis(0, 1.0); });
            queued_in_time.store(move_queued.get_future().wait_for(std::chrono::seconds(5)) ==
                                 std::future_status::ready);
        } else if (call == 1) {
            move_queued.set_value();
        }
    });
    const auto writes = [&] { return rig.st->command_count('W') + rig.st->command_count('H'); };
    const int before = writes();
    if (utc) {
        require_alpaca_error([&] { rig.driver->set_utc_date(std::chrono::system_clock::now()); },
                             alpacacore::AlpacaError::InvalidOperation);
    } else {
        require_alpaca_error([&] { rig.driver->set_site_latitude(10.0); }, alpacacore::AlpacaError::InvalidOperation);
    }
    mover.join();
    CHECK(queued_in_time.load());
    CHECK(writes() == before);
    CHECK(rig.starts(kRaMotor) == 1);  // the MoveAxis went out after the refused write
}

// Decision 0016 rule 6: the bound's stop releases mutex_ while it is on the wire. A renewing MoveAxis on the same axis
// that lands then keeps its own flags: Slewing stays true behind it and the bound stops it at its own 60 s.
TEST_CASE("SynScan MoveAxis - a renewal that lands while the bound's stop is on the wire stays bounded",
          "[synscan][telescope][goto-safety]") {
    MoveAxisBoundRig rig;
    rig.start_move(0);
    std::promise<void> renewal_queued;
    std::atomic<bool> queued_in_time{false};
    std::atomic<bool> fired{false};
    std::atomic<std::thread::id> renewer_id{};  // set by the renewal's own thread before it calls MoveAxis
    std::thread renewer;
    struct Cleanup {
        MoveAxisBoundRig& rig;
        std::thread& renewer;
        ~Cleanup() {
            {
                std::lock_guard<std::mutex> lock(rig.st->before_reply_mutex);
                rig.st->before_reply = nullptr;
            }
            sc_bound::seams_for_testing(*rig.driver).wire_turn_wait.set(nullptr);
            if (renewer.joinable()) renewer.join();
        }
    } cleanup{rig, renewer};
    // The renewal's turn wait signals it has set its flags and queued behind the stop.
    sc_bound::seams_for_testing(*rig.driver).wire_turn_wait.set([&] {
        if (std::this_thread::get_id() == renewer_id.load()) renewal_queued.set_value();
    });
    {
        std::lock_guard<std::mutex> lock(rig.st->before_reply_mutex);
        rig.st->before_reply = [&](const std::string& chunk) {
            // The bound's first stop command is on the wire: land a renewal now, before the handset answers.
            if (is_variable_rate_command(chunk, kRaMotor) && is_zero_rate_command(chunk) && !fired.exchange(true)) {
                renewer = std::thread([&] {
                    renewer_id.store(std::this_thread::get_id());
                    (void)rig.driver->move_axis(0, 2.0);
                });
                queued_in_time.store(renewal_queued.get_future().wait_for(std::chrono::seconds(5)) ==
                                     std::future_status::ready);
            }
        };
    }
    const int starts = rig.starts(kRaMotor);
    rig.advance(std::chrono::seconds(61));
    renewer.join();
    CHECK(queued_in_time.load());
    CHECK(rig.starts(kRaMotor) == starts + 1);              // the renewal's rate went out after the stop
    CHECK(read_slewing(*rig.driver) == SlewingRead::True);  // the renewed move, not the stopped one
    const int stops = rig.stops(kRaMotor);
    // The renewal's cap body must be parked before the clock moves, or a step lands before its first wait.
    REQUIRE(rig.clock.wait_for_waiter_thread(rig.bound_thread.load(), std::chrono::seconds(5)));
    rig.advance(std::chrono::seconds(61));  // the renewal's own 60 s
    CHECK(rig.stops(kRaMotor) == stops + kStopCommands);
    CHECK(read_slewing(*rig.driver) == SlewingRead::Threw);
}

// #2651 (I8): the cap's verified stop on axis 0 checks that axis alone. Axis 1 keeps jogging, so the position on axis 1
// keeps changing: equatorial, Dec moves and RA stays; AltAz, altitude moves and azimuth stays, while RA and Dec both
// move. A check on RA and Dec together never sees axis 0 still, sends the stop three times and raises "still reports
// motion" for a stop that landed. The handset's `e` (RA/Dec) and `z` (Az/Alt) replies move as such a mount's would.
TEST_CASE("SynScan MoveAxis - a cap stop on one axis verifies while the other axis keeps jogging",
          "[synscan][telescope][goto-safety]") {
    const bool alt_az = GENERATE(false, true);
    INFO((alt_az ? "AltAz" : "equatorial"));
    MoveAxisBoundRig rig(alt_az ? 160 : 50);
    std::atomic<unsigned> reads{0};  // before the cleanup: the hook uses it until the cleanup clears the hook
    struct Cleanup {
        MoveAxisBoundRig& rig;
        ~Cleanup() {
            std::lock_guard<std::mutex> lock(rig.st->before_reply_mutex);
            rig.st->before_reply = nullptr;
        }
    } cleanup{rig};
    rig.start_move(0);
    rig.advance(std::chrono::seconds(30));
    rig.start_move(1);  // axis 1 jogs from 30 s; its own cap is due at 90 s
    {
        std::lock_guard<std::mutex> lock(rig.st->before_reply_mutex);
        rig.st->before_reply = [&](const std::string& chunk) {
            if (chunk.empty() || (chunk[0] != 'e' && chunk[0] != 'z')) return;
            const unsigned moved = 0x10000000u + (++reads) * 0x00020000u;  // about 63 arcsec a read
            char reply[32];
            if (chunk[0] == 'z') {  // azimuth (axis 0) stays; altitude (axis 1) moves; equatorial, both move
                std::snprintf(reply, sizeof(reply), "%08X,%08X#", alt_az ? 0x40000000u : moved, moved);
            } else {  // RA (axis 0) stays and Dec (axis 1) moves; AltAz, both move
                std::snprintf(reply, sizeof(reply), "%08X,%08X#", alt_az ? moved : 0x40000000u, moved);
            }
            rig.st->set_position(reply);
        };
    }
    rig.advance(std::chrono::seconds(35));        // 65 s: axis 0's cap fired at 60 s and its stop had 3 s to verify
    CHECK(rig.stops(kRaMotor) == kStopCommands);  // one stop, verified: never resent
    CHECK(rig.stops(kDecMotor) == 0);             // axis 1 still jogs
    std::string message;
    CHECK(read_slewing(*rig.driver, &message) == SlewingRead::Threw);
    CHECK(message.find("ran 60 s, the longest allowed; the driver stopped it") != std::string::npos);
    CHECK(message.find("still reports motion") == std::string::npos);
    CHECK(rig.warns.load() == 0);
}

// The cap's verification reads the stopped axis's own alt-az coordinate: azimuth for axis 0, altitude for axis 1. An
// axis that keeps moving after the stop fails the stop, whatever the other coordinate does.
TEST_CASE("SynScan MoveAxis - an alt-az cap stop whose axis keeps moving is resent and fails after 3 stops",
          "[synscan][telescope][goto-safety]") {
    const int axis = GENERATE(0, 1);
    const int motor = axis == 0 ? kRaMotor : kDecMotor;
    MoveAxisBoundRig rig(160);
    std::atomic<unsigned> reads{0};  // before the cleanup: the hook uses it until the cleanup clears the hook
    struct Cleanup {
        MoveAxisBoundRig& rig;
        ~Cleanup() {
            std::lock_guard<std::mutex> lock(rig.st->before_reply_mutex);
            rig.st->before_reply = nullptr;
        }
    } cleanup{rig};
    rig.start_move(axis);
    {
        std::lock_guard<std::mutex> lock(rig.st->before_reply_mutex);
        rig.st->before_reply = [&](const std::string& chunk) {
            if (chunk.empty() || chunk[0] != 'z') return;
            const unsigned moved = 0x10000000u + (++reads) * 0x00100000u;  // about 316 arcsec a read
            char reply[32];
            std::snprintf(reply, sizeof(reply), "%08X,%08X#", axis == 0 ? moved : 0x40000000u,
                          axis == 0 ? 0x40000000u : moved);
            rig.st->set_position(reply);
        };
    }
    rig.advance(std::chrono::seconds(70));
    CHECK(rig.stops(motor) == 3 * kStopCommands);
    std::string message;
    CHECK(read_slewing(*rig.driver, &message) == SlewingRead::Threw);
    CHECK(message.find("still reports motion after 3 stops") != std::string::npos);
}

// The equatorial cap check reads Dec for axis 1: a Dec jog that keeps moving after its stop fails the stop.
TEST_CASE("SynScan MoveAxis - an equatorial Dec cap stop whose axis keeps moving is resent and fails after 3 stops",
          "[synscan][telescope][goto-safety]") {
    MoveAxisBoundRig rig;
    std::atomic<unsigned> reads{0};  // before the cleanup: the hook uses it until the cleanup clears the hook
    struct Cleanup {
        MoveAxisBoundRig& rig;
        ~Cleanup() {
            std::lock_guard<std::mutex> lock(rig.st->before_reply_mutex);
            rig.st->before_reply = nullptr;
        }
    } cleanup{rig};
    rig.start_move(1);
    {
        std::lock_guard<std::mutex> lock(rig.st->before_reply_mutex);
        rig.st->before_reply = [&](const std::string& chunk) {
            if (chunk.empty() || chunk[0] != 'e') return;
            const unsigned moved = 0x10000000u + (++reads) * 0x00100000u;  // about 316 arcsec a read
            char reply[32];
            std::snprintf(reply, sizeof(reply), "%08X,%08X#", 0x40000000u, moved);
            rig.st->set_position(reply);
        };
    }
    rig.advance(std::chrono::seconds(70));
    CHECK(rig.stops(kDecMotor) == 3 * kStopCommands);
    std::string message;
    CHECK(read_slewing(*rig.driver, &message) == SlewingRead::Threw);
    CHECK(message.find("still reports motion after 3 stops") != std::string::npos);
}

// A reading that jitters by 10 arcsec is still: the azimuth is compared in degrees, not scaled by 15 twice.
TEST_CASE("SynScan MoveAxis - an alt-az cap stop verifies an azimuth that jitters within the stillness tolerance",
          "[synscan][telescope][goto-safety]") {
    MoveAxisBoundRig rig(160);
    std::atomic<unsigned> reads{0};
    struct Cleanup {
        MoveAxisBoundRig& rig;
        ~Cleanup() {
            std::lock_guard<std::mutex> lock(rig.st->before_reply_mutex);
            rig.st->before_reply = nullptr;
        }
    } cleanup{rig};
    rig.start_move(0);
    {
        std::lock_guard<std::mutex> lock(rig.st->before_reply_mutex);
        rig.st->before_reply = [&](const std::string& chunk) {
            if (chunk.empty() || chunk[0] != 'z') return;
            const unsigned azimuth = 0x40000000u + (++reads % 3) * 0x00004000u;  // up to 128 counts, about 10 arcsec
            char reply[32];
            std::snprintf(reply, sizeof(reply), "%08X,%08X#", azimuth, 0x40000000u);
            rig.st->set_position(reply);
        };
    }
    rig.advance(std::chrono::seconds(65));
    CHECK(rig.stops(kRaMotor) == kStopCommands);  // one stop, verified: never resent
    std::string message;
    CHECK(read_slewing(*rig.driver, &message) == SlewingRead::Threw);
    CHECK(message.find("ran 60 s, the longest allowed; the driver stopped it") != std::string::npos);
    CHECK(rig.warns.load() == 0);
}

// The GOTO flag is the whole mount's and reads false during a jog; a handset that reports it set after the cap's stop
// has not stopped.
TEST_CASE("SynScan MoveAxis - a cap stop the handset still reports as slewing fails after 3 stops",
          "[synscan][telescope][goto-safety]") {
    MoveAxisBoundRig rig;
    rig.start_move(0);
    rig.st->report_slewing.store(true);
    rig.advance(std::chrono::seconds(70));
    CHECK(rig.stops(kRaMotor) == 3 * kStopCommands);
    std::string message;
    CHECK(read_slewing(*rig.driver, &message) == SlewingRead::Threw);
    CHECK(message.find("still reports motion after 3 stops") != std::string::npos);
    rig.st->report_slewing.store(false);
}

// The cap stop puts RA's tracking mode back after its rate-0 stop and Tracking reads true; a Dec stop writes none.
TEST_CASE("SynScan MoveAxis - a cap stop restores the RA tracking mode and a Dec cap stop writes none",
          "[synscan][telescope][goto-safety]") {
    const int axis = GENERATE(0, 1);
    MoveAxisBoundRig rig;
    rig.start_move(axis);
    const int writes = rig.st->command_count('T');
    rig.advance(std::chrono::seconds(65));
    CHECK(rig.stops(axis == 0 ? kRaMotor : kDecMotor) == kStopCommands);
    CHECK(rig.st->command_count('T') == writes + (axis == 0 ? 1 : 0));
    CHECK(rig.st->tracking_mode.load() == 1);
    CHECK(rig.driver->get_tracking());
    // A stop on the other axis clears the retained cap error.
    rig.driver->move_axis(1 - axis, 0.0);
    CHECK_FALSE(rig.driver->get_slewing());
}

// The verified stop frees the axis: a pulse on it starts, where a jog flag left set would refuse it.
TEST_CASE("SynScan MoveAxis - a cap stop leaves its axis free for a pulse", "[synscan][telescope][goto-safety]") {
    const int axis = GENERATE(0, 1);
    MoveAxisBoundRig rig;
    rig.start_move(axis);
    rig.advance(std::chrono::seconds(65));
    CHECK_NOTHROW(rig.driver->pulse_guide(axis == 0 ? 2 : 0, 100));  // East on RA, North on Dec
}

// The initiator lock normally keeps this claim current. Cancel it after the ticket and before the send check.
TEST_CASE("SynScan MoveAxis - a skipped wire turn leaves the axis free for guiding",
          "[synscan][telescope][motion-owner][3632]") {
    const int axis = GENERATE(0, 1);
    MoveAxisBoundRig rig;
    const int rates = rig.st->command_count('P');
    sc_bound::seams_for_testing(*rig.driver).wire_turn_wait.set([&] {
        sc_bound::cancel_motion_for_testing(*rig.driver);
    });
    REQUIRE_NOTHROW(rig.driver->move_axis(axis, 1.0));
    sc_bound::seams_for_testing(*rig.driver).wire_turn_wait.set({});
    CHECK(rig.st->command_count('P') == rates);
    CHECK(rig.bound_spawns.load() == 0);
    CHECK_FALSE(rig.driver->get_slewing());
    REQUIRE_NOTHROW(rig.driver->pulse_guide(axis == 0 ? 2 : 0, 100));
    CHECK(rig.st->command_count('P') > rates);
}

TEST_CASE("SynScan MoveAxis - a skipped renewal keeps the previous jog bounded",
          "[synscan][telescope][motion-owner][3632]") {
    MoveAxisBoundRig rig;
    rig.start_move(1);
    const int rates = rig.st->command_count('P');
    sc_bound::seams_for_testing(*rig.driver).wire_turn_wait.set([&] {
        sc_bound::cancel_motion_for_testing(*rig.driver);
    });
    REQUIRE_NOTHROW(rig.driver->move_axis(1, 2.0));
    sc_bound::seams_for_testing(*rig.driver).wire_turn_wait.set({});
    CHECK(rig.st->command_count('P') == rates);
    CHECK(rig.driver->get_slewing());
    require_alpaca_error([&] { rig.driver->pulse_guide(0, 100); }, alpacacore::AlpacaError::InvalidOperation);
    REQUIRE(rig.clock.wait_for_waiter_thread(rig.bound_thread.load(), std::chrono::seconds(5)));
    rig.advance(std::chrono::seconds(65));
    CHECK(rig.stops(kDecMotor) == kStopCommands);
}

TEST_CASE("SynScan MoveAxis - a zero rate or a verified AbortSlew frees the jogging axis for a pulse",
          "[synscan][telescope][goto-safety][motion-owner]") {
    const int axis = GENERATE(0, 1);
    CAPTURE(axis);
    MoveAxisBoundRig rig;
    rig.start_move(axis);
    SECTION("zero rate") { rig.driver->move_axis(axis, 0.0); }
    SECTION("AbortSlew") {
        const auto verify = abort_slew_named(*rig.driver);
        REQUIRE(advance_body_until(rig.clock, verify, [&] { return !rig.driver->get_slewing(); }));
    }
    const int rates = rig.st->command_count('P');
    REQUIRE_NOTHROW(rig.driver->pulse_guide(axis == 0 ? 2 : 0, 100));  // East on RA, North on Dec
    CHECK(rig.st->command_count('P') > rates);
}

// The RA cap stop's restore did not land, so the mode stays owed: the handset reads 0 after the stop, and the next RA
// jog must keep the mode the client had and restore it at its own stop, not take that 0 for the client's mode.
TEST_CASE("SynScan MoveAxis - an RA cap stop whose tracking restore failed keeps the mode for the next RA stop",
          "[synscan][telescope][goto-safety]") {
    MoveAxisBoundRig rig;
    rig.start_move(0);
    rig.st->reject_tracking.store(true);  // the cap's `T` restore times out
    rig.advance(std::chrono::seconds(65));
    rig.st->reject_tracking.store(false);
    REQUIRE(rig.st->tracking_mode.load() == 0);  // the RA stop ended tracking and its restore never landed
    CHECK_FALSE(rig.driver->get_tracking());
    REQUIRE_NOTHROW(rig.driver->move_axis(0, 1.0));
    REQUIRE_NOTHROW(rig.driver->move_axis(0, 0.0));
    CHECK(rig.st->tracking_mode.load() == 1);
    CHECK(rig.driver->get_tracking());
}

// A time limit that cannot start stops the axis it just started; Dec has no tracking mode to put back.
TEST_CASE("SynScan MoveAxis - a Dec time limit that cannot start stops the axis and leaves Tracking on",
          "[synscan][telescope][goto-safety]") {
    MoveAxisBoundRig rig;
    sc_bound::seams_for_testing(*rig.driver).move_axis_cap_spawn.set([](std::function<void()>) -> std::thread {
        throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
    });
    const int writes = rig.st->command_count('T');
    CHECK_THROWS_AS(rig.driver->move_axis(1, 1.0), alpacacore::AlpacaException);
    CHECK(rig.stops(kDecMotor) == kStopCommands);
    CHECK(rig.st->command_count('T') == writes);
    sc_bound::poll_status_now_for_testing(*rig.driver);
    CHECK(rig.driver->get_tracking());
}

// #2856, #3905: the axis is stopped by the driver, so its MoveAxis ends in the lease book too.
TEST_CASE("SynScan MoveAxis - a renewal whose time limit cannot start ends that MoveAxis in the lease book (#3905)",
          "[synscan][telescope][goto-safety][move-axis-lease]") {
    MoveAxisBoundRig rig;
    auto& book = rig.driver->move_axis_leases();
    rig.start_move(1);
    book.note_move_axis("client-1", 1, 1.0, std::chrono::steady_clock::now(), book.generation());
    sc_bound::seams_for_testing(*rig.driver).move_axis_cap_spawn.set([](std::function<void()>) -> std::thread {
        throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
    });
    CHECK_THROWS_AS(rig.driver->move_axis(1, 0.5), alpacacore::AlpacaException);
    CHECK(rig.stops(kDecMotor) == kStopCommands);
    CHECK_FALSE(book.move_axis_running());
}

// Decision 0016 rule 6: a cap body that finds at its wire turn that a newer MoveAxis owns the axis sends no stop. The
// renewal sets its flags and queues behind the body's ticket while the body waits for its turn.
TEST_CASE("SynScan MoveAxis - a renewal that lands before the cap stop takes its turn leaves the stop unsent",
          "[synscan][telescope][goto-safety]") {
    MoveAxisBoundRig rig;
    rig.start_move(0);
    const std::thread::id cap = rig.bound_thread.load();
    std::promise<void> renewal_queued;
    std::atomic<bool> queued_in_time{false};
    std::atomic<bool> fired{false};
    std::atomic<bool> signalled{false};
    std::atomic<std::thread::id> renewer_id{};
    std::thread renewer;
    struct Cleanup {
        MoveAxisBoundRig& rig;
        std::thread& renewer;
        ~Cleanup() {
            sc_bound::seams_for_testing(*rig.driver).wire_turn_wait.set(nullptr);
            if (renewer.joinable()) renewer.join();
        }
    } cleanup{rig, renewer};
    sc_bound::seams_for_testing(*rig.driver).wire_turn_wait.set([&] {
        const auto self = std::this_thread::get_id();
        if (self == cap && !fired.exchange(true)) {
            // The cap body waits for its turn: land a renewal, and wait until it waits behind it, its flags set.
            renewer = std::thread([&] {
                renewer_id.store(std::this_thread::get_id());
                (void)rig.driver->move_axis(0, 2.0);
            });
            queued_in_time.store(renewal_queued.get_future().wait_for(std::chrono::seconds(5)) ==
                                 std::future_status::ready);
        } else if (self == renewer_id.load() && !signalled.exchange(true)) {
            renewal_queued.set_value();
        }
    });
    const int starts = rig.starts(kRaMotor);
    rig.advance(std::chrono::seconds(61));
    renewer.join();
    CHECK(queued_in_time.load());
    CHECK(rig.stops(kRaMotor) == 0);                        // the old body sent nothing
    CHECK(rig.starts(kRaMotor) == starts + 1);              // the renewal's rate went out
    CHECK(read_slewing(*rig.driver) == SlewingRead::True);  // the renewed move, not the stopped one
}

// #2412 follow-up: the verified AbortSlew, the GOTO that never starts, the 16-bit (V3) landing check and the Sync
// bound (util/motion_guards.h, #2405).
namespace {

constexpr const char* kStopNotVerified = "AbortSlew: the mount still reports motion after 3 stops";

// A GOTO under way on the fake clock: the handset reports it in progress until a cancel it does not ignore.
std::unique_ptr<alpacacore::TelescopeDriver> start_hanging_goto(FakeSynScanHandset& st,
                                                                alpacacore::test::FakeMountServer& server,
                                                                alpacacore::test::FakeTaskClock& clock) {
    auto driver = connect_with_hanging_goto(st, server, clock);
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(5.5, 20.0));
    REQUIRE(wait_until([&] { return st.goto_count.load() > 0; }, 5s));
    return driver;
}

std::unique_ptr<alpacacore::TelescopeDriver> make_v3_driver(int port, alpacacore::util::TaskClock& clock) {
    return alpacacore::vendor::synscan::create_synscan_telescope_with_site(
        0, endpoint(port), alpacacore::vendor::synscan::SynScanVersion::V3, std::nullopt, std::nullopt, std::nullopt,
        std::nullopt, alpacacore::vendor::synscan::SynScanAlignmentSetting::Auto, clock);
}

}  // namespace

TEST_CASE("SynScan AbortSlew - cancelling either owner while the resend queues prevents another stop",
          "[synscan][telescope][goto-safety][motion-owner]") {
    namespace sc = alpacacore::vendor::synscan;
    const bool cancel_slot = GENERATE(false, true);
    CAPTURE(cancel_slot);
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    std::atomic<bool> queued{false};
    auto driver = start_hanging_goto(*st, server, clock);
    st->ignore_cancels = 100;
    const auto verify = abort_slew_named(*driver);
    REQUIRE(clock.wait_for_waiter_thread(verify, 5s));
    // At the resend's turn the first ownership check has passed, and the driver holds no lock.
    sc::seams_for_testing(*driver).wire_turn_wait.set([&] {
        queued = true;
        if (cancel_slot)
            sc::cancel_slew_slot_for_testing(*driver);
        else
            sc::cancel_motion_for_testing(*driver);
    });
    REQUIRE(advance_body_until(clock, verify, [&] { return queued.load(); }));
    sc::seams_for_testing(*driver).wire_turn_wait.set({});
    CHECK(st->command_count('M') == 1);
    st->ignore_cancels = 0;
    driver->set_connected(false);
}

TEST_CASE("SynScan AbortSlew - a stop the mount ignores is resent and fails after 3 stops",
          "[synscan][telescope][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = start_hanging_goto(*st, server, clock);
    st->ignore_cancels.store(100);

    // AbortSlew returns once the stops are sent (#3202); the slew slot verifies them and keeps the failure.
    const auto verify = abort_slew_named(*driver);
    REQUIRE(advance_body_until(clock, verify, [&] { return read_slewing(*driver) != SlewingRead::True; }));
    CHECK(st->command_count('M') == 3);  // the stop and two resends, then no more
    CHECK(st->goto_in_progress());
    // Slewing raises it: the mount may still be moving.
    std::string message;
    CHECK(read_slewing(*driver, &message) == SlewingRead::Threw);
    CHECK(message == kStopNotVerified);
    st->ignore_cancels.store(0);
    driver->set_connected(false);
}

TEST_CASE("SynScan AbortSlew - a stop lost on the wire is resent and verifies", "[synscan][telescope][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = start_hanging_goto(*st, server, clock);
    st->ignore_cancels.store(1);

    const auto verify = abort_slew_named(*driver);
    REQUIRE(advance_body_until(clock, verify, [&] { return read_slewing(*driver) != SlewingRead::True; }));
    CHECK(st->command_count('M') == 2);  // the first stop did not take; the resend did
    CHECK_FALSE(st->goto_in_progress());
    CHECK(read_slewing(*driver) == SlewingRead::False);
    driver->set_connected(false);
}

// ConformU's STANDARD target for AbortSlew is 1 s; the verified stop polls for seconds on a handset (#3202). So
// AbortSlew returns with the clock standing still, and Slewing reads true until the slot has verified the stop.
TEST_CASE("SynScan AbortSlew - returns before the stop is verified and Slewing waits for it (#3202)",
          "[synscan][telescope][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = start_hanging_goto(*st, server, clock);
    st->ignore_cancels.store(1);  // the GOTO keeps running until the resend

    auto verify_body = name_next_slew_body(*driver);
    std::atomic<bool> returned{false};
    std::thread caller([&] {
        try {
            driver->abort_slew();
        } catch (...) {  // NOLINT(bugprone-empty-catch) the CHECKs below decide
        }
        returned.store(true);
    });
    const bool returned_without_clock = wait_until([&] { return returned.load(); }, 3s);
    while (!returned.load()) {
        clock.advance(std::chrono::seconds(1));  // release an inline verification so the thread can join
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    caller.join();
    CHECK(returned_without_clock);
    if (returned_without_clock) {
        CHECK(st->command_count('M') == 1);
        CHECK(read_slewing(*driver) == SlewingRead::True);  // not verified yet: the GOTO is still running
    }
    REQUIRE(verify_body.wait_for(std::chrono::seconds(5)) == std::future_status::ready);
    const auto verify = verify_body.get();
    REQUIRE(advance_body_until(clock, verify, [&] { return read_slewing(*driver) != SlewingRead::True; }));
    CHECK(read_slewing(*driver) == SlewingRead::False);
    CHECK(st->command_count('M') == 2);
    CHECK_FALSE(st->goto_in_progress());
    driver->set_connected(false);
}

// The handset clears its GOTO flag at the `M` but the mount keeps moving for a round (#3202 review): the poll
// publishes slewing false, yet the stop is not verified. Slewing must not read false until the verify ends.
TEST_CASE("SynScan AbortSlew - Slewing stays true while the stop is verified though the GOTO flag cleared (#3202)",
          "[synscan][telescope][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = start_hanging_goto(*st, server, clock);
    // Past the 8 s start window, so only the poll and the driver's own state say whether the mount is slewing.
    (void)advance_until(clock, [] { return false; }, std::chrono::seconds(1), 9);
    st->drift_counts.store(2000);  // the position keeps moving through every stop: the verify cannot pass

    const auto verify = abort_slew_named(*driver);
    SlewingRead read = SlewingRead::True;
    (void)advance_body_until(clock, verify, [&] {
        read = read_slewing(*driver);
        return read != SlewingRead::True;
    });
    CHECK(read == SlewingRead::Threw);  // never False over a moving mount
    driver->set_connected(false);
}

// The handset takes up to 1.5 s to answer the `T` just after a stop (EQM-35 Pro, 2026-12-28): AbortSlew returns without
// that answer, and Tracking keeps the mode the client asked for meanwhile.
TEST_CASE("SynScan AbortSlew - returns while the handset still owes the answer to the tracking restore (#4196)",
          "[synscan][telescope][abort][tracking]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = start_hanging_goto(*st, server, clock);
    REQUIRE_NOTHROW(driver->set_tracking(true));
    st->hold_tracking_write.store(true);

    auto abort = std::async(std::launch::async, [&] { driver->abort_slew(); });
    const bool returned = abort.wait_for(std::chrono::seconds(5)) == std::future_status::ready;
    const bool held = st->wait_tracking_write_held();
    CHECK(returned);
    CHECK(held);
    CHECK(driver->get_tracking());
    CHECK(read_slewing(*driver) == SlewingRead::True);
    st->release_tracking_write();
    REQUIRE_NOTHROW(abort.get());
    CHECK(last_tracking_write(*st) == 2);
    CHECK(wait_until([&] { return st->tracking_mode.load() == 2; }, 5s));
    driver->set_connected(false);
}

// The stop check carries AbortSlew's wire turn, so a command the client sends before that thread runs waits for the
// restore: a `T` after a MoveAxis start would end the jog.
TEST_CASE("SynScan AbortSlew - a MoveAxis sent before the tracking restore goes out after it (#4196)",
          "[synscan][telescope][abort][tracking][moveaxis]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = start_hanging_goto(*st, server, clock);
    REQUIRE_NOTHROW(driver->set_tracking(true));
    const auto before = st->command_snapshot().size();
    alpacacore::test::Latch check_start;
    alpacacore::vendor::synscan::seams_for_testing(*driver).slew_spawn.set([&](std::function<void()> body) {
        return std::thread([&check_start, body = std::move(body)] {
            check_start.block();
            body();
        });
    });
    REQUIRE_NOTHROW(driver->abort_slew());
    std::atomic<bool> queued{false};
    alpacacore::vendor::synscan::seams_for_testing(*driver).wire_turn_wait.set([&] { queued = true; });
    auto jog = std::async(std::launch::async, [&] { driver->move_axis(0, 1.0); });
    const bool jog_queued = wait_until([&] { return queued.load(); }, 5s);
    const bool jog_waits = jog.wait_for(std::chrono::milliseconds(200)) == std::future_status::timeout;
    check_start.release();
    REQUIRE_NOTHROW(jog.get());
    alpacacore::vendor::synscan::seams_for_testing(*driver).wire_turn_wait.set({});
    CHECK(jog_queued);
    CHECK(jog_waits);
    const auto sent = st->command_snapshot();
    std::size_t restore = 0;
    std::size_t start = 0;
    for (std::size_t i = before; i < sent.size(); ++i) {
        if (sent[i][0] == 'T') restore = i;
        if (start == 0 && sent[i][0] == 'P' && !is_zero_rate_command(sent[i])) start = i;
    }
    REQUIRE(restore != 0);
    REQUIRE(start != 0);
    CHECK(restore < start);
    driver->set_connected(false);
}

TEST_CASE("SynScan AbortSlew - a refused stop check still restores tracking (#4196)",
          "[synscan][telescope][abort][tracking]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = start_hanging_goto(*st, server, clock);
    REQUIRE_NOTHROW(driver->set_tracking(true));
    const int writes = st->command_count('T');
    alpacacore::vendor::synscan::seams_for_testing(*driver).slew_spawn.set([](std::function<void()>) -> std::thread {
        throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
    });
    CHECK_THROWS(driver->abort_slew());
    CHECK(st->command_count('T') == writes + 1);
    CHECK(driver->get_tracking());
    REQUIRE_NOTHROW(driver->set_tracking(false));  // the wire turn was passed on
    driver->set_connected(false);
}

TEST_CASE("SynScan AbortSlew - with nothing moving a failed tracking restore raises (#4196)",
          "[synscan][telescope][abort][tracking]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    REQUIRE_NOTHROW(driver->set_tracking(true));
    st->reject_tracking.store(true);
    require_alpaca_error([&] { driver->abort_slew(); }, alpacacore::AlpacaError::DriverException);
    CHECK_FALSE(driver->get_tracking());
    st->reject_tracking.store(false);
    REQUIRE_NOTHROW(driver->abort_slew());
    CHECK(driver->get_tracking());
    driver->set_connected(false);
}

// The resend's `T` is read at its own turn and its failure is published (#1722, decision 0016 rule 6).
TEST_CASE("SynScan AbortSlew - a resend whose tracking restore fails leaves Tracking false (#3202)",
          "[synscan][telescope][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = start_hanging_goto(*st, server, clock);
    REQUIRE_NOTHROW(driver->set_tracking(true));
    st->ignore_cancels.store(1);  // the first stop is lost; the resend lands

    const auto verify = abort_slew_named(*driver);
    CHECK(driver->get_tracking());    // the first restore was answered
    st->reject_tracking.store(true);  // the resend's `T` is dropped
    REQUIRE(advance_body_until(clock, verify, [&] { return read_slewing(*driver) != SlewingRead::True; }));
    st->reject_tracking.store(false);
    CHECK_FALSE(driver->get_tracking());  // the RA stop ended tracking and its restore did not land
    driver->set_connected(false);
}

// A Tracking=false written during the verify is the mode the resend keeps: no `T` goes out for the old mode.
TEST_CASE("SynScan AbortSlew - a Tracking write during the verify is not undone by the resend (#3202)",
          "[synscan][telescope][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = start_hanging_goto(*st, server, clock);
    REQUIRE_NOTHROW(driver->set_tracking(true));
    st->ignore_cancels.store(1);

    const auto verify = abort_slew_named(*driver);
    REQUIRE_NOTHROW(driver->set_tracking(false));
    REQUIRE(advance_body_until(clock, verify, [&] { return read_slewing(*driver) != SlewingRead::True; }));
    CHECK_FALSE(driver->get_tracking());
    CHECK(st->tracking_mode.load() == 0);  // the handset is not tracking either
    driver->set_connected(false);
}

// The resend takes its wire ticket, then a newer motion command claims the mount while the resend waits for its turn:
// at its turn the verify no longer owns, so it sends no stop and no tracking restore (#3202).
TEST_CASE("SynScan AbortSlew - a resend whose turn finds a newer command sends nothing (#3202)",
          "[synscan][telescope][goto-safety][motion-owner]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    std::atomic<std::thread::id> worker{};
    std::atomic<bool> finished{false};
    std::atomic<bool> resend_queued{false};
    std::atomic<bool> newer_queued{false};
    auto driver = start_hanging_goto(*st, server, clock);
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);
    // The AbortSlew verify runs on the slew slot; its reads take no wire turn, so its only turn is the resend's.
    alpacacore::vendor::synscan::seams_for_testing(*driver).slew_spawn.set([&](std::function<void()> body) {
        return std::thread([&, body = std::move(body)] {
            worker = std::this_thread::get_id();
            body();
            finished = true;
        });
    });
    st->ignore_cancels.store(1);  // the first stop is lost, so the verify resends

    REQUIRE_NOTHROW(driver->abort_slew());
    REQUIRE(st->command_count('M') == 1);
    // The resend (the slot thread's turn) holds there, ticket taken, until the newer command has queued behind it.
    alpacacore::vendor::synscan::seams_for_testing(*driver).wire_turn_wait.set([&] {
        if (std::this_thread::get_id() == worker.load()) {
            resend_queued = true;
            (void)wait_until([&] { return newer_queued.load(); }, 5s);
        } else {
            newer_queued = true;
        }
    });
    // Step only while the slot thread itself waits on the clock: the paused poll always does, so stepping on any
    // waiter could spend the budget while the verify was still on the socket.
    const auto step = [&] {
        if (finished.load() || clock.wait_for_waiter_thread(worker.load(), 10ms)) {
            clock.advance(250ms);
            clock.wait_for_woken_settled(2s);
        }
    };
    REQUIRE(wait_until([&] {
        step();
        return resend_queued.load();
    }));
    auto newer = std::async(std::launch::async, [&] { driver->move_axis(0, 1.0); });  // claims after the resend queued
    REQUIRE(wait_until([&] { return newer_queued.load(); }, 5s));
    REQUIRE_NOTHROW(newer.get());
    alpacacore::vendor::synscan::seams_for_testing(*driver).wire_turn_wait.set({});
    REQUIRE(wait_until([&] {
        step();
        return finished.load();
    }));
    CHECK(st->command_count('M') == 1);                 // the superseded verify sent no second stop
    CHECK(read_slewing(*driver) == SlewingRead::True);  // the MoveAxis owns the state
    driver->set_connected(false);
}

// A stop the mount ignored three times fails the AbortSlew; the failed abort must not leave the driver believing a park
// is under way, so the next Park starts its own GOTO.
TEST_CASE("SynScan AbortSlew - a failed verification of a stop leaves no park under way",
          "[synscan][telescope][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = start_hanging_goto(*st, server, clock);
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);
    st->ignore_cancels.store(100);
    CHECK_THROWS(alpacacore::test::abort_slew_stepping(clock, *driver));  // the verify on the slew slot fails
    st->ignore_cancels.store(0);

    alpacacore::test::call_stepping(clock, [&] { driver->park(); });
    CHECK(wait_until([&] { return st->goto_count.load() == 2; }, 5s));
    driver->set_connected(false);
}

// A park stop that failed leaves the mount possibly moving, so a later AbortSlew still verifies its stop.
TEST_CASE("SynScan Unpark - a failed park stop leaves the mount counted as moving for the next AbortSlew",
          "[synscan][telescope][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = connect_with_hanging_goto(*st, server, clock);
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);
    REQUIRE_NOTHROW(driver->park());
    REQUIRE(wait_until([&] { return st->goto_count.load() > 0; }, 5s));
    REQUIRE(advance_until(clock, [&] { return read_slewing(*driver) == SlewingRead::True; }));  // the park's read
    st->ignore_cancels.store(100);
    CHECK_THROWS(alpacacore::test::call_stepping(clock, [&] { driver->unpark(); }));
    st->ignore_cancels.store(0);

    const int position_reads = st->command_count('e');
    alpacacore::test::abort_slew_stepping(clock, *driver);
    CHECK(st->command_count('e') > position_reads);  // the abort read the mount to check that it stopped
    driver->set_connected(false);
}

// A Disconnect ends the verification of a park stop at its next exchange boundary; Unpark then fails with that reason.
// (AbortSlew verifies on the slew slot since #3202 and writes nothing when a disconnect ends it.)
TEST_CASE("SynScan disconnect - a Disconnect during a verified stop is named in the stop failure",
          "[synscan][telescope][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = connect_with_hanging_goto(*st, server, clock);
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);
    REQUIRE_NOTHROW(driver->park());
    REQUIRE(wait_until([&] { return st->goto_count.load() > 0; }, 5s));
    std::atomic<bool> closing{false};
    alpacacore::vendor::synscan::seams_for_testing(*driver).closing.set([&] { closing = true; });
    std::atomic<std::thread::id> stopper{};
    std::atomic<bool> stopped{false};
    std::string message;
    int code = 0;
    std::thread stop([&] {
        stopper = std::this_thread::get_id();
        code = alpacacore::test::error_code_of([&] { driver->unpark(); }, &message);
        stopped = true;
    });
    REQUIRE(wait_until([&] { return stopper.load() != std::thread::id{}; }, 5s));
    REQUIRE(clock.wait_for_waiter_thread(stopper.load(), 5s));  // its stops went out; it waits to read the mount
    std::thread disconnect([&] { driver->set_connected(false); });
    REQUIRE(wait_until([&] { return closing.load(); }, 5s));
    clock.drain_until([&] { return stopped.load(); }, 250ms, 10s);
    stop.join();
    disconnect.join();
    alpacacore::vendor::synscan::seams_for_testing(*driver).closing.set({});
    CHECK(code == alpacacore::AlpacaError::DriverException);
    CHECK(message == "Unpark could not stop the park slew: the stop was not verified");
}

TEST_CASE("SynScan async - a GOTO the mount never starts fails with a stop and no repeat GOTO",
          "[synscan][telescope][async][slewfailure][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    st->no_motion.store(true);
    st->land_on_goto.store(false);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));

    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(5.5, 20.0));
    REQUIRE(wait_until([&] { return st->goto_count.load() > 0; }, 5s));
    REQUIRE(advance_until(clock, [&] { return read_slewing(*driver) != SlewingRead::True; }));

    std::string message;
    CHECK(read_slewing(*driver, &message) == SlewingRead::Threw);
    CHECK(message.find("the mount never started") != std::string::npos);
    CHECK(st->goto_count.load() == 1);   // not repeated as a far miss (#1105): it never ran
    CHECK(st->command_count('M') >= 1);  // and stopped all the same
    driver->set_connected(false);
}

TEST_CASE("SynScan GOTO - an unconfirmed start keeps the error when three stops fail verification",
          "[synscan][telescope][goto-safety]") {
    const bool dec_drift = GENERATE(false, true);
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    st->no_motion.store(true);  // The handset never reports a GOTO in progress.
    st->land_on_goto.store(false);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    std::atomic<std::thread::id> worker{};
    std::atomic<bool> finished{false};
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, 10s));
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);
    alpacacore::vendor::synscan::seams_for_testing(*driver).slew_spawn.set([&](std::function<void()> body) {
        return std::thread([&, body = std::move(body)] {
            worker = std::this_thread::get_id();
            body();
            finished = true;
        });
    });

    // Each position read moves more than the stop tolerance, in RA or in Dec alone.
    (dec_drift ? st->drift_dec_counts : st->drift_counts).store(1000);
    driver->slew_to_coordinates_async(5.5, 20.0);
    REQUIRE(wait_until([&] { return st->goto_count.load() == 1; }, 5s));
    // Step only while the slew body itself waits on the clock. advance_until() meets any waiter, and the paused poll is
    // always one, so virtual time could run out its steps while the body was still on the socket.
    REQUIRE(wait_until([&] {
        if (finished.load() || clock.wait_for_waiter_thread(worker.load(), 10ms)) {
            clock.advance(250ms);
            clock.wait_for_woken_settled(2s);
        }
        return read_slewing(*driver) == SlewingRead::Threw;
    }));

    std::string message;
    REQUIRE(read_slewing(*driver, &message) == SlewingRead::Threw);
    CHECK(message.find("the mount never started moving") != std::string::npos);
    CHECK(message.find(kStopNotVerified) != std::string::npos);
    CHECK(message.find("the mount may still be moving") != std::string::npos);
    CHECK(st->command_count('M') == 3);
    CHECK(st->goto_count.load() == 1);
    st->drift_counts.store(0);
    st->drift_dec_counts.store(0);
    driver->set_connected(false);
}

TEST_CASE("SynScan V3 - a 16-bit GOTO that comes to rest far from its target fails",
          "[synscan][telescope][async][slewfailure][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    st->land_on_goto.store(false);  // the GOTO runs its 1.5 s and the position never moves
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = make_v3_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));

    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(5.5, 20.0));
    REQUIRE(wait_until([&] { return st->goto_count.load() > 0; }, 5s));
    // The slew body parked beside the status poll, so its first 'L' read ran before any step, inside the GOTO's 1.5 s.
    // advance_until() steps once any waiter (the poll) is parked, so on a loaded runner virtual time could pass the
    // 1.5 s before the body's first read, and the body then saw a GOTO that never started (#2852).
    REQUIRE(clock.wait_for_waiters(2, std::chrono::seconds(5)));
    REQUIRE(advance_until(clock, [&] { return read_slewing(*driver) != SlewingRead::True; }));

    std::string message;
    CHECK(read_slewing(*driver, &message) == SlewingRead::Threw);
    CHECK(message.find("from the target") != std::string::npos);
    CHECK(st->goto_count.load() == 1);
    driver->set_connected(false);
}

TEST_CASE("SynScan Sync - a Sync more than 5 degrees from the mount's position is refused",
          "[synscan][telescope][goto-safety]") {
    auto st = make_handset();
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::synscan::create_synscan_telescope(
        0, endpoint(server.port()), alpacacore::vendor::synscan::SynScanVersion::V4);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    const double ra = driver->get_right_ascension();
    const double dec = driver->get_declination();
    REQUIRE(dec < 80.0);

    require_alpaca_error([&] { driver->sync_to_coordinates(ra, dec + 6.0); }, alpacacore::AlpacaError::InvalidValue);
    CHECK(st->command_count('s') == 0);  // nothing sent
    CHECK(std::abs(driver->get_declination() - dec) < 0.01);

    REQUIRE_NOTHROW(driver->sync_to_coordinates(ra, dec + 4.0));  // within the bound
    CHECK(st->command_count('s') == 1);
    driver->set_connected(false);
}

// #2642: a configured sync bound refuses a Sync just past it and takes one just inside it.
TEST_CASE("SynScan Sync - a configured 2 degree bound refuses 2.1 degrees and takes 1.9",
          "[synscan][telescope][goto-safety][motion-limits]") {
    auto st = make_handset();
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::synscan::create_synscan_telescope(
        0, endpoint(server.port()), alpacacore::vendor::synscan::SynScanVersion::V4);
    driver->set_max_sync_offset_degrees(2.0);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    const double ra = driver->get_right_ascension();
    const double dec = driver->get_declination();
    REQUIRE(dec < 80.0);
    require_alpaca_error([&] { driver->sync_to_coordinates(ra, dec + 2.1); }, alpacacore::AlpacaError::InvalidValue);
    CHECK(st->command_count('s') == 0);
    REQUIRE_NOTHROW(driver->sync_to_coordinates(ra, dec + 1.9));
    CHECK(st->command_count('s') == 1);
    driver->set_connected(false);
}

TEST_CASE("SynScan - the client-silence watchdog stops driver motion no client renews",
          "[synscan][telescope][goto-safety]") {
    const bool goto_motion = GENERATE(false, true);
    auto st = make_handset();
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::synscan::create_synscan_telescope(
        0, endpoint(server.port()), alpacacore::vendor::synscan::SynScanVersion::V4);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    const int cancels = st->command_count('M');
    if (goto_motion) {
        st->goto_never_ends.store(true);
        REQUIRE_NOTHROW(driver->slew_to_coordinates_async(5.5, 20.0));
        REQUIRE(wait_until([&] { return st->goto_count.load() > 0; }, 5s));
    } else {
        REQUIRE_NOTHROW(driver->move_axis(1, 1.0));
    }
    const auto t0 = std::chrono::steady_clock::now();
    driver->note_client_activity(t0);
    CHECK_FALSE(driver->stop_motion_if_client_silent(t0 + std::chrono::seconds(29), std::chrono::seconds(30)));
    CHECK(driver->stop_motion_if_client_silent(t0 + std::chrono::seconds(31), std::chrono::seconds(30)));
    CHECK(st->command_count('M') > cancels);
    CHECK_FALSE(st->goto_in_progress());
    CHECK(read_slewing(*driver) == SlewingRead::False);
    driver->set_connected(false);
}

// Both dead-man guards apply (#2412 Decisions): a client-silence watchdog stop of a MoveAxis ends the move for the
// 60 s bound too, so the bound later sends no stop of its own and leaves no "ran 60 s" error behind.
TEST_CASE("SynScan MoveAxis - a client-silence watchdog stop leaves the 60 s bound nothing to do",
          "[synscan][telescope][goto-safety]") {
    MoveAxisBoundRig rig;
    rig.start_move(1);
    rig.advance(std::chrono::seconds(31));
    const auto t0 = std::chrono::steady_clock::now();
    rig.driver->note_client_activity(t0);
    bool stopped = false;
    // The watchdog's AbortSlew verifies its stop on the task clock.
    rig.call_parked([&] {
        stopped = rig.driver->stop_motion_if_client_silent(t0 + std::chrono::seconds(31), std::chrono::seconds(30));
    });
    CHECK(stopped);
    const int stops = rig.stops(kDecMotor);
    CHECK(stops >= kStopCommands);
    CHECK(read_slewing(*rig.driver) == SlewingRead::False);
    rig.advance(std::chrono::seconds(35));  // past the move's 60 s
    CHECK(rig.stops(kDecMotor) == stops);
    CHECK(read_slewing(*rig.driver) == SlewingRead::False);
    CHECK(rig.infos.load() == 0);
    CHECK(rig.warns.load() == 0);
}

// #2412 (#2652 review): every stop after a motion fault is verified, as AbortSlew's: the slew deadline, a failed
// Park, the MoveAxis cap, a refused start that displaced a body, and Unpark during a Park.
namespace {

// Steps virtual time in 1 s steps up to just short of the slew deadline, then in 50 ms steps until `pred` holds, so
// the verified stop's reads land inside its rounds.
bool advance_past_deadline(alpacacore::test::FakeTaskClock& clock, alpacacore::util::TaskClock::clock::time_point since,
                           const std::function<bool()>& pred, std::chrono::seconds deadline = kSlewDeadline) {
    if (!advance_virtual_until(
            clock, [&] { return clock.now() - since >= deadline - std::chrono::seconds(2); }, deadline)) {
        return false;
    }
    return advance_until(clock, pred, std::chrono::milliseconds(50), 400);
}

}  // namespace

TEST_CASE("SynScan async - a GOTO past its deadline whose stop the mount ignores fails after 3 stops",
          "[synscan][telescope][async][slewfailure][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = start_hanging_goto(*st, server, clock);
    st->ignore_cancels.store(100);
    const auto started = clock.now();

    std::string message;
    REQUIRE(advance_past_deadline(clock, started, [&] {
        message.clear();
        return read_slewing(*driver, &message) != SlewingRead::True;
    }));
    CHECK(read_slewing(*driver, &message) == SlewingRead::Threw);
    CHECK(message.find(kStopNotVerified) != std::string::npos);
    CHECK(message.find("the mount was stopped") == std::string::npos);
    CHECK(st->command_count('M') == 3);
    CHECK(st->goto_in_progress());
    st->ignore_cancels.store(0);
    driver->set_connected(false);
}

TEST_CASE("SynScan async - a GOTO past its deadline whose first stop is lost gets it resent and verified",
          "[synscan][telescope][async][slewfailure][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = start_hanging_goto(*st, server, clock);
    st->ignore_cancels.store(1);
    const auto started = clock.now();

    REQUIRE(advance_past_deadline(clock, started, [&] { return read_slewing(*driver) != SlewingRead::True; }));
    std::string message;
    CHECK(read_slewing(*driver, &message) == SlewingRead::Threw);
    CHECK(message == "Slew timed out after 120 s; the mount was stopped");
    CHECK(st->command_count('M') == 2);
    CHECK_FALSE(st->goto_in_progress());
    driver->set_connected(false);
}

TEST_CASE("SynScan Park - a Park that fails while the mount ignores the stop fails after 3 stops",
          "[synscan][telescope][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = connect_with_hanging_goto(*st, server, clock);
    st->ignore_cancels.store(100);
    REQUIRE_NOTHROW(driver->park());
    REQUIRE(wait_until([&] { return st->goto_count.load() > 0; }, 5s));
    const auto started = clock.now();

    std::string message;
    REQUIRE(advance_past_deadline(
        clock, started,
        [&] {
            message.clear();
            return read_slewing(*driver, &message) != SlewingRead::True;
        },
        kParkDeadline));
    CHECK(read_slewing(*driver, &message) == SlewingRead::Threw);
    CHECK(message.find(kStopNotVerified) != std::string::npos);
    CHECK(st->command_count('M') == 3);
    st->ignore_cancels.store(0);
    driver->set_connected(false);
}

TEST_CASE("SynScan Unpark - a park stop the mount ignores is resent and fails after 3 stops",
          "[synscan][telescope][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = connect_with_hanging_goto(*st, server, clock);
    REQUIRE_NOTHROW(driver->park());
    REQUIRE(wait_until([&] { return st->goto_count.load() > 0; }, 5s));
    st->ignore_cancels.store(100);

    std::string thrown;
    try {
        alpacacore::test::call_stepping(clock, [&] { driver->unpark(); });
    } catch (const alpacacore::AlpacaException& ex) {
        thrown = ex.what();
    }
    CHECK(thrown.find(kStopNotVerified) != std::string::npos);
    CHECK(st->command_count('M') == 3);
    std::string message;
    CHECK(read_slewing(*driver, &message) == SlewingRead::Threw);
    CHECK(message.find(kStopNotVerified) != std::string::npos);
    st->ignore_cancels.store(0);
    driver->set_connected(false);
}

TEST_CASE("SynScan async - a refused start whose stop the mount ignores leaves Slewing raising it",
          "[synscan][telescope][async][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = start_hanging_goto(*st, server, clock);
    st->ignore_cancels.store(100);
    alpacacore::vendor::synscan::seams_for_testing(*driver).slew_spawn.set([](std::function<void()>) -> std::thread {
        throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
    });

    CHECK_THROWS(alpacacore::test::call_stepping(clock, [&] { driver->slew_to_coordinates_async(6.0, 25.0); }));
    CHECK(st->command_count('M') == 3);
    std::string message;
    CHECK(read_slewing(*driver, &message) == SlewingRead::Threw);
    CHECK(message.find(kStopNotVerified) != std::string::npos);
    st->ignore_cancels.store(0);
    driver->set_connected(false);
}

// A retried AbortSlew clears the failure the first one stored (#575), so Slewing reads true during the new verify
// and not the old error.
TEST_CASE("SynScan AbortSlew - a retried AbortSlew does not leave the old failure raised during its verify (#3202)",
          "[synscan][telescope][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = start_hanging_goto(*st, server, clock);
    st->ignore_cancels.store(100);
    const auto verify = abort_slew_named(*driver);
    // Not verified: the stop is kept for Slewing.
    REQUIRE(advance_body_until(clock, verify, [&] { return read_slewing(*driver) == SlewingRead::Threw; }));

    st->ignore_cancels.store(0);
    const auto retried = abort_slew_named(*driver);
    CHECK(read_slewing(*driver) == SlewingRead::True);  // the new verify is running; the old error is cleared
    REQUIRE(advance_body_until(clock, retried, [&] { return read_slewing(*driver) != SlewingRead::True; }));
    CHECK(read_slewing(*driver) == SlewingRead::False);
    driver->set_connected(false);
}

// The stop check cannot start (no thread): the stops went out, AbortSlew throws, and Slewing raises why (#3202).
TEST_CASE("SynScan AbortSlew - a refused stop check throws after the stops and leaves Slewing raising it (#3202)",
          "[synscan][telescope][async][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = start_hanging_goto(*st, server, clock);
    alpacacore::vendor::synscan::seams_for_testing(*driver).slew_spawn.set([](std::function<void()>) -> std::thread {
        throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
    });

    CHECK_THROWS(driver->abort_slew());
    CHECK(st->command_count('M') == 1);  // the stops went out before the refusal
    std::string message;
    CHECK(read_slewing(*driver, &message) == SlewingRead::Threw);
    CHECK(message.find("the stop check did not start") != std::string::npos);
    driver->set_connected(false);
}

// #4146: a stored failure must not hide that the link is down (decision 0009 rule 1), and it outlives the fault.
TEST_CASE("SynScan - Slewing raises the link fault first, then the kept failure (#4146)",
          "[synscan][telescope][async][link]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = start_hanging_goto(*st, server, clock);
    alpacacore::vendor::synscan::seams_for_testing(*driver).slew_spawn.set([](std::function<void()>) -> std::thread {
        throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
    });
    CHECK_THROWS(driver->abort_slew());
    std::string kept;
    REQUIRE(read_slewing(*driver, &kept) == SlewingRead::Threw);
    REQUIRE(kept.find("the stop check did not start") != std::string::npos);

    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);
    st->silent.store(true);
    for (int i = 0; i < 3; ++i) alpacacore::vendor::synscan::poll_status_now_for_testing(*driver);
    REQUIRE_FALSE(driver->get_link_fault().empty());
    std::string message;
    CHECK(read_slewing(*driver, &message) == SlewingRead::Threw);
    CHECK(message.find("communications compromised") != std::string::npos);
    st->silent.store(false);
    alpacacore::vendor::synscan::poll_status_now_for_testing(*driver);
    REQUIRE(driver->get_link_fault().empty());
    CHECK(read_slewing(*driver, &message) == SlewingRead::Threw);
    CHECK(message == kept);
    driver->set_connected(false);
}

// A stop check that never started holds no stop under verification: past the GOTO's 8 s window nothing the driver
// started still counts as motion, so a site write is accepted (#3202, #3274).
TEST_CASE("SynScan AbortSlew - a refused stop check leaves no stop under verification for the site write",
          "[synscan][telescope][async][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = start_hanging_goto(*st, server, clock);
    (void)advance_until(clock, [] { return false; }, std::chrono::seconds(1), 9);  // past the 8 s GOTO window
    alpacacore::vendor::synscan::seams_for_testing(*driver).slew_spawn.set([](std::function<void()>) -> std::thread {
        throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
    });

    CHECK_THROWS(driver->abort_slew());
    CHECK(alpacacore::test::error_code_of([&] { driver->set_site_latitude(10.0); }) == 0);
    driver->set_connected(false);
}

// A verify that failed after 3 stops keeps its error for Slewing, but it is over: no stop is under verification once
// the body has returned, so a site write is accepted past the GOTO's 8 s window (#3202, #3274).
TEST_CASE("SynScan AbortSlew - a stop check that failed holds no stop under verification for the site write",
          "[synscan][telescope][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = start_hanging_goto(*st, server, clock);
    (void)advance_until(clock, [] { return false; }, std::chrono::seconds(1), 9);  // past the 8 s GOTO window
    const auto body_ended = std::make_shared<std::atomic<bool>>(false);            // the body thread never outlives it
    alpacacore::vendor::synscan::seams_for_testing(*driver).slew_spawn.set([body_ended](std::function<void()> body) {
        return std::thread([body_ended, body = std::move(body)] {
            body();
            body_ended->store(true);
        });
    });
    st->ignore_cancels.store(100);

    REQUIRE_NOTHROW(driver->abort_slew());
    REQUIRE(advance_until(clock, [&] { return body_ended->load(); }));
    std::string message;
    REQUIRE(read_slewing(*driver, &message) == SlewingRead::Threw);
    CHECK(message == kStopNotVerified);
    CHECK(alpacacore::test::error_code_of([&] { driver->set_site_latitude(10.0); }) == 0);
    st->ignore_cancels.store(0);
    driver->set_connected(false);
}

// A stop (here a Dec MoveAxis(1, 0)) ends the verify's claim while the verify body is still held at its resend's wire
// turn. From the stop on, the verify no longer holds Slewing true, though its body has not yet seen the stop (#3202).
TEST_CASE("SynScan AbortSlew - a stop that overtakes the verify ends its hold on Slewing at once",
          "[synscan][telescope][goto-safety][motion-owner]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    std::atomic<std::thread::id> worker{};
    std::atomic<bool> finished{false};
    std::atomic<bool> resend_queued{false};
    std::atomic<bool> newer_queued{false};
    std::atomic<bool> released{false};
    auto driver = start_hanging_goto(*st, server, clock);
    (void)advance_until(clock, [] { return false; }, std::chrono::seconds(1), 9);  // past the 8 s GOTO window
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);
    alpacacore::vendor::synscan::seams_for_testing(*driver).slew_spawn.set([&](std::function<void()> body) {
        return std::thread([&, body = std::move(body)] {
            worker = std::this_thread::get_id();
            body();
            finished = true;
        });
    });
    st->drift_counts.store(2000);  // the `M` clears the GOTO flag, but the mount keeps moving: the verify resends

    REQUIRE_NOTHROW(driver->abort_slew());
    // The resend holds at its turn, ticket taken, until the case has read Slewing behind the stop.
    alpacacore::vendor::synscan::seams_for_testing(*driver).wire_turn_wait.set([&] {
        if (std::this_thread::get_id() == worker.load()) {
            resend_queued = true;
            (void)wait_until([&] { return released.load(); }, 5s);
        } else {
            newer_queued = true;
        }
    });
    // A woken verify that reaches the held resend is off the clock until the stop queues: stop waiting for it then.
    const auto step = [&] {
        if (finished.load() || clock.wait_for_waiter_thread(worker.load(), 10ms)) {
            clock.advance(250ms);
            (void)wait_until([&] { return resend_queued.load() || clock.wait_for_woken_settled(10ms); }, 2s);
        }
    };
    REQUIRE(wait_until([&] {
        step();
        return resend_queued.load();
    }));
    alpacacore::vendor::synscan::poll_status_now_for_testing(*driver);               // the frame: no GOTO in progress
    CHECK(read_slewing(*driver) == SlewingRead::True);                               // the verify holds it
    auto stop = std::async(std::launch::async, [&] { driver->move_axis(1, 0.0); });  // cancels the verify's claim
    REQUIRE(wait_until([&] { return newer_queued.load(); }, 5s));
    CHECK(read_slewing(*driver) == SlewingRead::False);
    released = true;
    alpacacore::vendor::synscan::seams_for_testing(*driver).wire_turn_wait.set({});
    REQUIRE_NOTHROW(stop.get());
    REQUIRE(wait_until([&] {
        step();
        return finished.load();
    }));
    st->drift_counts.store(0);
    driver->set_connected(false);
}

TEST_CASE("SynScan MoveAxis - a 60 s bound stop the mount ignores fails after 3 stops",
          "[synscan][telescope][goto-safety]") {
    MoveAxisBoundRig rig;
    rig.start_move(0);  // RA: the fake handset drifts the RA field only
    rig.advance(std::chrono::seconds(55));
    rig.st->drift_counts.store(1000);  // the mount keeps moving through every stop
    for (int i = 0; i < 80; ++i) {     // 20 s in 250 ms steps, polling after each: the verify's reads land in rounds
        rig.clock.advance(std::chrono::milliseconds(250));
        REQUIRE(rig.clock.wait_for_woken_settled(std::chrono::seconds(10)));
        sc_bound::poll_status_now_for_testing(*rig.driver);
    }
    CHECK(rig.stops(kRaMotor) == 3 * kStopCommands);
    std::string message;
    CHECK(read_slewing(*rig.driver, &message) == SlewingRead::Threw);
    CHECK(message.find(kStopNotVerified) != std::string::npos);
    rig.st->drift_counts.store(0);
}

// #2652 review: the 16-bit (V3) landing gate's settle budget. A mount that keeps moving after the handset reports the
// GOTO done is never a far miss, and fails once it has not come to rest within 10 s.
TEST_CASE("SynScan V3 - a 16-bit GOTO that never comes to rest after the handset reports it done fails",
          "[synscan][telescope][async][slewfailure][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = make_v3_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));

    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(5.5, 20.0));
    REQUIRE(wait_until([&] { return st->goto_count.load() > 0; }, 5s));
    st->drift_counts.store(4);  // about 79 arcsec per 16-bit read: the mount never holds still
    // The slew body's first 'L' read must land inside the GOTO's 1.5 s, as in the far-miss case above (#2852): a body
    // still off the clock while the parked poll let the steps run saw a GOTO that never started (#3000).
    REQUIRE(clock.wait_for_waiters(2, std::chrono::seconds(5)));
    REQUIRE(advance_until(
        clock, [&] { return read_slewing(*driver) != SlewingRead::True; }, std::chrono::milliseconds(250), 200));

    std::string message;
    CHECK(read_slewing(*driver, &message) == SlewingRead::Threw);
    CHECK(message.find("did not come to rest after the handset reported it done") != std::string::npos);
    st->drift_counts.store(0);
    driver->set_connected(false);
}

// A send that fails on a link that stays up (#2753). The cases above this banner meet a hangup, which loses the link at
// once (decision 0009 rule 2a, #2718); a send timeout, EHOSTUNREACH or ENETUNREACH does not, and these cases run the
// failed-send paths for it through the wrapper's send-fault seam: the command is not written, the socket stays up, and
// the handset answers every other command.
namespace {

using SynScanSendFault = alpacacore::test::SendFaultGuard<alpacacore::vendor::synscan::SynScanProtocolWrapper>;

bool is_rate_command(const std::string& command) { return !command.empty() && command[0] == 'P'; }

// The stops the driver sends to end a motion: the cancel-GOTO and the axis rate commands.
bool is_stop_command(const std::string& command) {
    return !command.empty() && (command[0] == 'M' || command[0] == 'P');
}

}  // namespace

// The tracking restore goes out only when every stop was answered.
TEST_CASE("SynScan AbortSlew - a failed stop sends no tracking restore",
          "[synscan][telescope][goto-safety][send-fault]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = connect_with_hanging_goto(*st, server, clock);
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);
    REQUIRE_NOTHROW(driver->move_axis(0, 1.0));
    SynScanSendFault fault(EHOSTUNREACH, [](const std::string& c) { return !c.empty() && c[0] == 'M'; });
    fault.arm();
    const int tracking_writes = st->command_count('T');
    require_alpaca_error([&] { driver->abort_slew(); }, alpacacore::AlpacaError::DriverException);
    CHECK(fault.failed() >= 1);
    CHECK(st->command_count('T') == tracking_writes);
    fault.disarm();
    driver->set_connected(false);
}

TEST_CASE("SynScan deadline - AbortSlew taking over the timeout stop keeps its completion state",
          "[synscan][telescope][async][slewfailure]") {
    const bool never_started = GENERATE(false, true);
    const bool during_verification = GENERATE(false, true);
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    alpacacore::test::Latch timeout_stop;
    std::atomic<std::thread::id> body_id{};
    std::atomic<bool> saw_stop{false};
    std::atomic<bool> held{false};
    std::atomic<bool> abort_claimed{false};
    std::atomic<bool> released_after_claim{false};
    std::atomic<bool> body_done{false};
    SynScanSendFault observe(EHOSTUNREACH, [&](const std::string& command) {
        if (std::this_thread::get_id() != body_id.load()) return false;
        if (command == "M") saw_stop = true;
        if (saw_stop && command == (during_verification ? "L" : "M") && !held.exchange(true)) {
            timeout_stop.block();
            released_after_claim = abort_claimed.load();
        }
        return false;
    });
    st->goto_never_ends = !never_started;
    st->no_motion = never_started;
    st->land_on_goto = !never_started;
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, 10s));
    // The 120 s deadline spans the 30 s link freshness bound; the poll keeps serving fresh frames.
    alpacacore::vendor::synscan::seams_for_testing(*driver).slew_spawn.set([&](std::function<void()> body) {
        return std::thread([&, body = std::move(body)] {
            body_id = std::this_thread::get_id();
            body();
            body_done = true;
        });
    });
    observe.arm();
    driver->slew_to_coordinates_async(5.5, 20.0);
    REQUIRE(wait_until([&] { return st->goto_count.load() > 0; }, 5s));
    // A stopped mount enters this path at the start grace; a moving mount reaches its slew deadline.
    // Each step waits for the poll as well as the body, or a poll that runs late lets the link look stale.
    REQUIRE(advance_until(clock, [&] { return held.load(); }, 1s));
    REQUIRE(timeout_stop.wait_entered());
    alpacacore::vendor::synscan::seams_for_testing(*driver).wire_turn_wait.set([&] {
        abort_claimed = true;
        timeout_stop.release();
    });
    alpacacore::test::abort_slew_stepping(clock, *driver);
    alpacacore::vendor::synscan::seams_for_testing(*driver).wire_turn_wait.set({});
    REQUIRE(released_after_claim.load());
    REQUIRE(wait_until([&] { return body_done.load(); }, 5s));
    std::string failure;
    const auto completion = read_slewing(*driver, &failure);
    CAPTURE(never_started, during_verification, failure);
    CHECK(completion == SlewingRead::False);
    CHECK_FALSE(st->goto_in_progress());
    CHECK(st->command_count('M') == 2);  // one deadline cancel followed by the explicit abort
    driver->set_connected(false);
}

TEST_CASE("SynScan V3 - a blocking GOTO reports a stationary miss after measuring its landing",
          "[synscan][telescope][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    st->land_on_goto = false;
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = make_v3_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, 10s));
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);
    std::string message;
    const int code = alpacacore::test::error_code_of(
        [&] { alpacacore::test::call_stepping(clock, [&] { driver->slew_to_coordinates(5.5, 20.0); }); }, &message);
    CHECK(code == alpacacore::AlpacaError::DriverException);
    CHECK(message.find("from the target") != std::string::npos);
    CHECK(st->goto_count.load() == 1);
    driver->set_connected(false);
}

TEST_CASE("SynScan V3 - AbortSlew ends a drifting landing between position samples",
          "[synscan][telescope][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    std::promise<void> body_ended;
    auto ended = body_ended.get_future();
    auto driver = make_v3_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, 10s));
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);
    alpacacore::vendor::synscan::seams_for_testing(*driver).slew_body_exit.set([&] { body_ended.set_value(); });
    st->drift_counts = 12;
    driver->slew_to_coordinates_async(5.5, 20.0);
    REQUIRE(wait_until([&] { return st->goto_count.load() > 0; }, 5s));
    REQUIRE(clock.wait_for_waiters(2, 5s));
    REQUIRE(advance_until(clock, [&] { return st->drift_reads.load() >= 6; }, 100ms, 180));
    REQUIRE(clock.wait_for_waiters(2, 5s));  // the landing's next sample is still on virtual time
    st->drift_counts = 0;                    // the explicit stop can now confirm that the mount is stationary
    auto verify_body = name_next_slew_body(*driver);
    std::promise<std::thread::id> abort_thread;
    auto abort = std::async(std::launch::async, [&] {
        abort_thread.set_value(std::this_thread::get_id());
        driver->abort_slew();
    });
    const auto abort_id = abort_thread.get_future().get();
    const auto interrupted = ended.wait_for(2s);  // no clock advance can end the old body's wait here
    const auto done = [&] { return abort.wait_for(0s) == std::future_status::ready; };
    const bool completed = wait_until(
        [&] {
            if (!done() && clock.wait_for_waiter_thread(abort_id, 10ms)) clock.advance(50ms);
            return done();
        },
        10s);
    if (!completed) clock.drain_until(done, 100ms, 5s);
    REQUIRE(completed);
    REQUIRE_NOTHROW(abort.get());
    CHECK(interrupted == std::future_status::ready);
    // AbortSlew returned once its stops went out; the slew slot verifies them (#3202).
    REQUIRE(verify_body.wait_for(std::chrono::seconds(5)) == std::future_status::ready);
    const auto verify = verify_body.get();
    REQUIRE(advance_body_until(clock, verify, [&] { return read_slewing(*driver) != SlewingRead::True; }));
    CHECK(read_slewing(*driver) == SlewingRead::False);
    CHECK(st->goto_count.load() == 1);
    driver->set_connected(false);
}

TEST_CASE("SynScan V3 - unreadable coordinates cannot confirm either a GOTO start or its landing",
          "[synscan][telescope][goto-safety][send-fault]") {
    const bool reports_motion = GENERATE(false, true);
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    st->no_motion.store(!reports_motion);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = make_v3_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, 10s));
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);

    driver->slew_to_coordinates_async(5.5, 20.0);
    REQUIRE(wait_until([&] { return st->goto_count.load() == 1; }, 5s));
    // The first status read must precede any clock step so the running GOTO is observed.
    REQUIRE(clock.wait_for_waiters(2, 5s));
    SynScanSendFault fault(EHOSTUNREACH, [](const std::string& command) { return command == "E"; });
    fault.arm();
    REQUIRE(advance_until(clock, [&] { return read_slewing(*driver) == SlewingRead::Threw; }, 250ms, 200));
    std::string message;
    REQUIRE(read_slewing(*driver, &message) == SlewingRead::Threw);
    if (reports_motion) {
        CHECK(message.find("did not come to rest after the handset reported it done") != std::string::npos);
    } else {
        CHECK(message.find("the mount never started moving") != std::string::npos);
        CHECK(st->command_count('M') >= 1);
    }
    CHECK(fault.failed() >= 1);
    CHECK(st->goto_count.load() == 1);
    CHECK(driver->get_connected());
    fault.disarm();
    driver->set_connected(false);
}

// #2263: a MoveAxis whose rate command fails on a live link still keeps the slew error a refused GOTO stored.
TEST_CASE("SynScan MoveAxis - a dispatch whose send fails on a live link preserves a stored slew error",
          "[synscan][telescope][async][slewfailure][send-fault]") {
    auto st = make_handset();
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::synscan::create_synscan_telescope(
        0, endpoint(server.port()), alpacacore::vendor::synscan::SynScanVersion::V4);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);

    st->reject_goto.store(true);
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(5.5, 20.0));
    bool refused = false;
    for (int i = 0; i < 200 && !(refused = read_slewing(*driver) == SlewingRead::Threw); ++i) {
        std::this_thread::sleep_for(50ms);
    }
    REQUIRE(refused);

    st->reject_goto.store(false);
    SynScanSendFault fault(EHOSTUNREACH, is_rate_command);
    fault.arm();
    try {
        driver->move_axis(0, 1.0);
        FAIL("MoveAxis returned although its rate command could not be sent");
    } catch (const alpacacore::AlpacaException& ex) {
        CHECK(ex.error_code() == alpacacore::AlpacaError::DriverException);
    }
    CHECK(fault.failed() >= 1);
    CHECK(driver->get_connected());  // the link stayed up
    CHECK(read_slewing(*driver) == SlewingRead::Threw);
    fault.disarm();
    driver->set_connected(false);
}

// Rule 2 (#1836): a rate command that fails clears the window it armed, so IsPulseGuiding reads false at once, not for
// the pulse plus the 1 s completion delay. An earlier RA stop whose tracking restore timed out leaves the cached mode
// owed to the handset, so the pulse reads no `t` and the rate command is its first exchange after the slewing gate's
// `L`.
TEST_CASE("SynScan hold window - a failed pulse rate command leaves IsPulseGuiding false",
          "[synscan][telescope][hold-window][pulseguiding][send-fault]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock, 300);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    driver->set_tracking(true);
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);

    st->reject_tracking.store(true);
    REQUIRE_THROWS(driver->move_axis(0, 0.0));  // the stop lands, its tracking restore times out
    st->reject_tracking.store(false);

    SynScanSendFault fault(EHOSTUNREACH, is_rate_command);
    fault.arm();
    REQUIRE_THROWS(driver->pulse_guide(2, 500));  // East: RA; the rate command's write fails
    CHECK(fault.failed() >= 1);
    CHECK(driver->get_connected());
    CHECK_FALSE(driver->get_is_pulse_guiding());
    fault.disarm();
    driver->set_connected(false);
}

// #2263: a replacement no longer cuts the older pulse short; it supersedes it only once its own rate command has
// landed. The replacement's rate command fails: the older RA pulse was not superseded and gets no stop, its window is
// put back (IsPulseGuiding true) and its own end still stops the axis.
TEST_CASE("SynScan hold window - a replacement whose rate command fails leaves the older pulse running",
          "[synscan][telescope][hold-window][pulseguiding][motion-owner][send-fault]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock, 300);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    driver->set_tracking(true);
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);

    driver->pulse_guide(3, 3000);  // West: RA
    REQUIRE(driver->get_is_pulse_guiding());
    const int rate_commands = st->command_count('P');
    SynScanSendFault fault(EHOSTUNREACH, is_rate_command);
    fault.arm();
    // The rate command's own failure, not a slewing refusal: the older pulse was never stopped, so no failed stop of
    // it marked the axis as moving.
    require_alpaca_error([&] { driver->pulse_guide(2, 500); }, alpacacore::AlpacaError::DriverException);
    CHECK(fault.failed() >= 1);
    CHECK(st->command_count('P') == rate_commands);  // no stop of the older pulse reached the handset
    CHECK(driver->get_connected());
    CHECK(driver->get_is_pulse_guiding());
    CHECK_FALSE(driver->get_slewing());
    fault.disarm();
    driver->set_connected(false);
}

// #2263: a moving MoveAxis supersedes the pulse on its axis only once its own rate has landed. Its send fails here, so
// the Dec pulse got no stop and still owns its window; the MoveAxis left the axis reported as possibly moving, as a
// failed MoveAxis send always has.
TEST_CASE("SynScan hold window - a MoveAxis whose send fails leaves the pulse on its axis running",
          "[synscan][telescope][hold-window][pulseguiding][moveaxis][motion-owner][send-fault]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock, 300);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);

    driver->pulse_guide(0, 3000);  // North: Dec
    REQUIRE(driver->get_is_pulse_guiding());
    const int rate_commands = st->command_count('P');
    SynScanSendFault fault(EHOSTUNREACH, is_rate_command);
    fault.arm();
    REQUIRE_THROWS(driver->move_axis(1, 0.5));
    CHECK(fault.failed() >= 1);
    CHECK(st->command_count('P') == rate_commands);  // no stop of the pulse reached the handset
    CHECK(driver->get_connected());
    CHECK(driver->get_is_pulse_guiding());
    fault.disarm();
    driver->set_connected(false);
}

// AbortSlew whose stops fail leaves the slew state as it was (the mount may still be moving), but the pulse it cut
// short is over: its window is cleared, and the restore its RA stop owes stays (Tracking false). The cut-short pulse's
// blind stop lands, then the cancel-GOTO's send fails, and so does every axis stop after it.
TEST_CASE("SynScan hold window - an AbortSlew whose stop fails clears the window of a pulse it cut short",
          "[synscan][telescope][hold-window][pulseguiding][abort][send-fault]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock, 300);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    driver->set_tracking(true);
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);

    driver->pulse_guide(3, 3000);  // West: RA
    REQUIRE(driver->get_is_pulse_guiding());
    SynScanSendFault fault(EHOSTUNREACH, [](const std::string& c) { return !c.empty() && c[0] == 'M'; });
    fault.arm();
    require_alpaca_error([&] { driver->abort_slew(); }, alpacacore::AlpacaError::DriverException);
    CHECK(fault.failed() >= 1);
    CHECK(driver->get_connected());
    CHECK_FALSE(driver->get_is_pulse_guiding());
    CHECK_FALSE(driver->get_tracking());
    fault.disarm();
    driver->set_connected(false);
}

// The cut-short pulse's own blind stop lands, so its axis is not left reported as moving even though the AbortSlew
// that cut it short failed: the next pulse on that axis starts.
TEST_CASE("SynScan hold window - a cancelled pulse whose stop lands leaves its axis free after a failed AbortSlew",
          "[synscan][telescope][hold-window][pulseguiding][abort][send-fault]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock, 300);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);

    driver->pulse_guide(0, 3000);  // North: Dec
    SynScanSendFault fault(EHOSTUNREACH, [](const std::string& c) { return !c.empty() && c[0] == 'M'; });
    fault.arm();
    require_alpaca_error([&] { driver->abort_slew(); }, alpacacore::AlpacaError::DriverException);
    CHECK_FALSE(driver->get_is_pulse_guiding());  // the Dec window is cleared too, not only RA's
    fault.disarm();
    CHECK_NOTHROW(driver->pulse_guide(0, 100));
    driver->set_connected(false);
}

// The cut-short pulse's own blind stop fails too: its axis stays reported as moving, so a pulse on it is refused.
TEST_CASE("SynScan hold window - a cancelled pulse whose stop fails leaves its axis reading as moving",
          "[synscan][telescope][hold-window][pulseguiding][abort][send-fault]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock, 300);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);

    driver->pulse_guide(0, 3000);  // North: Dec
    SynScanSendFault fault(EHOSTUNREACH, is_rate_command);
    fault.arm();
    require_alpaca_error([&] { alpacacore::test::call_stepping(clock, [&] { driver->abort_slew(); }); },
                         alpacacore::AlpacaError::DriverException);
    fault.disarm();
    require_alpaca_error([&] { driver->pulse_guide(0, 100); }, alpacacore::AlpacaError::InvalidOperation);
    driver->set_connected(false);
}

// A failed cancel releases the pulse it cut short once: a later canceller that fails owes nothing from that pulse.
TEST_CASE("SynScan hold window - a pulse released by a failed AbortSlew owes no restore to the next failed one",
          "[synscan][telescope][hold-window][pulseguiding][abort][send-fault]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock, 300);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    driver->set_tracking(true);
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);

    driver->pulse_guide(3, 3000);  // West: RA
    SynScanSendFault fault(EHOSTUNREACH, [](const std::string& c) { return !c.empty() && c[0] == 'M'; });
    fault.arm();
    require_alpaca_error([&] { driver->abort_slew(); }, alpacacore::AlpacaError::DriverException);
    CHECK_FALSE(driver->get_tracking());  // the failed cancel left the restore owed
    fault.disarm();
    driver->set_tracking(true);  // the client's own write lands the restore
    CHECK(driver->get_tracking());
    fault.arm();
    require_alpaca_error([&] { driver->abort_slew(); }, alpacacore::AlpacaError::DriverException);
    CHECK(driver->get_tracking());  // no pulse was cut short by this one
    fault.disarm();
    driver->set_connected(false);
}

// With Tracking switched off during an RA pulse a failed cancel of it owes no restore: a keypad switch-on is still
// seen.
TEST_CASE("SynScan hold window - a failed AbortSlew of an RA pulse with Tracking off owes no restore",
          "[synscan][telescope][hold-window][pulseguiding][abort][send-fault]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock, 300);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    driver->set_tracking(true);
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);

    driver->pulse_guide(3, 3000);  // West: RA
    driver->set_tracking(false);
    SynScanSendFault fault(EHOSTUNREACH, [](const std::string& c) { return !c.empty() && c[0] == 'M'; });
    fault.arm();
    require_alpaca_error([&] { driver->abort_slew(); }, alpacacore::AlpacaError::DriverException);
    fault.disarm();
    CHECK_FALSE(driver->get_is_pulse_guiding());
    st->tracking_mode.store(1);              // the keypad switches tracking on
    clock.advance(std::chrono::seconds(4));  // past the 3 s the handset's tracking read is not believed after a stop
    alpacacore::vendor::synscan::poll_status_now_for_testing(*driver);
    CHECK(driver->get_tracking());
    driver->set_connected(false);
}

// MoveAxis(axis, 0) releases the pulse on its own axis when its stop fails, and only that one.
TEST_CASE("SynScan hold window - a MoveAxis stop that fails clears the window of the pulse on its axis",
          "[synscan][telescope][hold-window][pulseguiding][moveaxis][send-fault]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    std::optional<bool> guiding_at_cap_start;
    auto driver = make_driver(server.port(), clock, 300);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);

    // A failed stop starts a cap for the possibly moving axis. The cancelled pulse must already be released.
    sc_bound::seams_for_testing(*driver).move_axis_cap_spawn.set([&](std::function<void()> body) {
        guiding_at_cap_start = driver->get_is_pulse_guiding();
        return std::thread(std::move(body));
    });
    driver->pulse_guide(0, 3000);  // North: Dec
    SynScanSendFault fault(EHOSTUNREACH, [](const std::string& c) { return !c.empty() && c[0] == 'P'; });
    fault.arm();
    REQUIRE_THROWS(alpacacore::test::call_stepping(clock, [&] { driver->move_axis(1, 0.0); }));
    CHECK(fault.failed() >= 1);
    REQUIRE(guiding_at_cap_start.has_value());
    CHECK_FALSE(*guiding_at_cap_start);
    CHECK_FALSE(driver->get_is_pulse_guiding());
    fault.disarm();
    driver->set_connected(false);
}

TEST_CASE("SynScan deadline - AbortSlew claims the timeout stop before sending or while its verifier sleeps",
          "[synscan][telescope][goto-safety]") {
    const bool before_stop = GENERATE(false, true);
    alpacacore::test::FakeTaskClock clock;
    auto handset = make_handset(clock);
    alpacacore::test::FakeMountServer server(handset->responder());
    REQUIRE(server.ok());
    alpacacore::test::Latch stop_ticket;
    std::atomic<std::thread::id> worker{};
    std::atomic<bool> queued{false};
    auto driver = connect_with_hanging_goto(*handset, server, clock);
    alpacacore::vendor::synscan::seams_for_testing(*driver).slew_spawn.set([&](std::function<void()> body) {
        return std::thread([&, body = std::move(body)] {
            worker = std::this_thread::get_id();
            body();
        });
    });
    alpacacore::vendor::synscan::seams_for_testing(*driver).wire_turn_wait.set([&] {
        if (!before_stop || !handset->goto_count.load()) return;
        if (std::this_thread::get_id() == worker.load() && !queued.exchange(true)) {
            stop_ticket.block();  // the timeout worker has a ticket but has not sent its first stop
        } else {
            stop_ticket.release();
        }
    });
    driver->slew_to_coordinates_async(5.5, 20.0);
    REQUIRE(wait_until([&] { return handset->goto_count.load() == 1; }, 5s));
    // Each step waits for the poll as well as the worker, or a poll that runs late lets the link look stale.
    REQUIRE(advance_until(
        clock,
        [&] {
            if (before_stop) return queued.load();
            // The first verifier wait.
            return handset->command_count('M') == 1 && clock.wait_for_waiter_thread(worker.load(), 0ms);
        },
        1s));
    alpacacore::test::abort_slew_stepping(clock, *driver);
    alpacacore::vendor::synscan::seams_for_testing(*driver).wire_turn_wait.set({});
    CHECK_FALSE(driver->get_slewing());
    driver->set_connected(false);
    CHECK(handset->command_count('M') == (before_stop ? 1 : 2));
    CHECK_FALSE(handset->goto_in_progress());
}

// #2412: a deadline stop that fails says the mount may still be moving. The status reads answer (the GOTO is still in
// progress) and only the stops fail, so the deadline body's failure is the kept text Slewing raises.
TEST_CASE("SynScan async - a deadline stop that fails says the mount may still be moving (#2412)",
          "[synscan][telescope][async][slewfailure][goto-safety][send-fault]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = connect_with_hanging_goto(*st, server, clock);

    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(5.5, 20.0));
    REQUIRE(wait_until([&] { return st->goto_count.load() > 0; }, 5s));
    const auto started = clock.now();
    REQUIRE(
        advance_virtual_until(clock, [&] { return clock.now() - started >= kSlewDeadline - std::chrono::seconds(3); }));
    REQUIRE(read_slewing(*driver) == SlewingRead::True);
    SynScanSendFault fault(EHOSTUNREACH, is_stop_command);
    fault.arm();
    std::string message;
    REQUIRE(advance_virtual_until(
        clock,
        [&] {
            message.clear();
            return read_slewing(*driver, &message) != SlewingRead::True;
        },
        std::chrono::seconds(30)));
    REQUIRE(read_slewing(*driver, &message) == SlewingRead::Threw);
    CHECK(fault.failed() >= 1);
    // The kept text, not re-recorded by the async body's dispatch-failure path, which would clear Slewing on a mount
    // that may still be moving.
    CHECK(message.rfind("Slew timed out after 120 s; stopping after failure failed: ", 0) == 0);
    CHECK(message.find("the mount may still be moving") != std::string::npos);
    CHECK(message.find("the mount was stopped") == std::string::npos);
    CHECK(message.find(kStopNotVerified) == std::string::npos);  // the stop's own error, not a verification's
    CHECK(driver->get_connected());
    fault.disarm();
    driver->set_connected(false);
}

// #2412: the tracking restore follows a stop only when every stop was answered. A failed stop leaves the mount
// possibly moving and the mode untouched.
TEST_CASE("SynScan async - a deadline stop that fails sends no tracking restore (#2412)",
          "[synscan][telescope][async][slewfailure][goto-safety][send-fault]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = connect_with_hanging_goto(*st, server, clock);

    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(5.5, 20.0));
    REQUIRE(wait_until([&] { return st->goto_count.load() > 0; }, 5s));
    const auto started = clock.now();
    REQUIRE(
        advance_virtual_until(clock, [&] { return clock.now() - started >= kSlewDeadline - std::chrono::seconds(3); }));
    const int tracking_writes = st->command_count('T');
    SynScanSendFault fault(EHOSTUNREACH, is_stop_command);
    fault.arm();
    REQUIRE(advance_virtual_until(
        clock, [&] { return read_slewing(*driver) != SlewingRead::True; }, std::chrono::seconds(30)));
    CHECK(fault.failed() >= 1);
    CHECK(st->command_count('T') == tracking_writes);
    fault.disarm();
    driver->set_connected(false);
}

// A client that turned tracking off during the slew has mode 0 cached: the deadline's stop restores nothing.
TEST_CASE("SynScan async - a deadline stop writes no tracking mode when the client turned tracking off (#2412)",
          "[synscan][telescope][async][slewfailure][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = connect_with_hanging_goto(*st, server, clock);

    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(5.5, 20.0));
    REQUIRE(wait_until([&] { return st->goto_count.load() > 0; }, 5s));
    REQUIRE_NOTHROW(driver->set_tracking(false));
    const int tracking_writes = st->command_count('T');
    const auto started = clock.now();
    REQUIRE(advance_past_deadline(clock, started, [&] { return read_slewing(*driver) != SlewingRead::True; }));
    CHECK(st->command_count('T') == tracking_writes);
    CHECK(st->tracking_mode.load() == 0);
    driver->set_connected(false);
}

namespace {
// A poll while a GOTO runs does not believe the handset's tracking read (#3224): the commanded mode stands. One
// slewing query answered 0 makes this poll believe the keypad's mode, so the frame can differ from the driver's cache.
void poll_believing_the_keypad(FakeSynScanHandset& st, alpacacore::TelescopeDriver& driver) {
    st.gate_l_ms.store(1);
    alpacacore::vendor::synscan::poll_status_now_for_testing(driver);
}
}  // namespace

// The deadline's failed stop publishes nothing about tracking: the frame keeps what the handset last reported.
TEST_CASE("SynScan async - a deadline stop that fails does not write the cached tracking mode into the frame (#2412)",
          "[synscan][telescope][async][slewfailure][goto-safety][send-fault]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = connect_with_hanging_goto(*st, server, clock);
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);

    start_slew_parked(clock, *driver, 5.5, 20.0);
    REQUIRE(wait_until([&] { return st->goto_count.load() > 0; }, 5s));
    st->tracking_mode.store(0);  // the keypad turned tracking off; the driver's cache keeps the old mode
    poll_believing_the_keypad(*st, *driver);
    REQUIRE_FALSE(driver->get_tracking());
    const auto started = clock.now();
    REQUIRE(
        advance_virtual_until(clock, [&] { return clock.now() - started >= kSlewDeadline - std::chrono::seconds(3); }));
    SynScanSendFault fault(EHOSTUNREACH, is_stop_command);
    fault.arm();
    // Polled after each step but the one that ends the slew, so the frame is the one the deadline's stop left.
    bool ended = false;
    for (int step = 0; step < 30 && !ended; ++step) {
        clock.advance(std::chrono::seconds(1));
        clock.wait_for_woken_settled(std::chrono::seconds(10));
        ended = read_slewing(*driver) != SlewingRead::True;
        if (!ended) alpacacore::vendor::synscan::poll_status_now_for_testing(*driver);
    }
    REQUIRE(ended);
    CHECK(fault.failed() >= 1);
    CHECK_FALSE(driver->get_tracking());
    fault.disarm();
    driver->set_connected(false);
}

namespace {

// A GOTO the handset accepts but never reports in progress, so the driver's start grace fails and its stop runs.
std::unique_ptr<alpacacore::TelescopeDriver> connect_with_unstarted_goto(FakeSynScanHandset& st,
                                                                         alpacacore::test::FakeMountServer& server,
                                                                         alpacacore::test::FakeTaskClock& clock) {
    st.no_motion.store(true);
    st.land_on_goto.store(false);
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    return driver;
}

// Names the slew body's thread through the spawn seam; steps the clock 250 ms at a time while that body waits on it.
class SlewBodyThread {
public:
    void install(alpacacore::TelescopeDriver& driver) {
        alpacacore::vendor::synscan::seams_for_testing(driver).slew_spawn.set([this](std::function<void()> body) {
            return std::thread([this, body = std::move(body)] {
                id_ = std::this_thread::get_id();
                body();
                finished_ = true;
            });
        });
    }
    std::thread::id id() const { return id_.load(); }
    bool finished() const { return finished_.load(); }
    bool on_body_thread() const { return std::this_thread::get_id() == id_.load(); }
    bool waiting(alpacacore::test::FakeTaskClock& clock) const {
        return finished_.load() || clock.wait_for_waiter_thread(id_.load(), 10ms);
    }
    // Steps only while the body waits: the paused poll is always parked on the clock, so a bare step could run ahead
    // of a body that is still on the socket.
    bool step_until(alpacacore::test::FakeTaskClock& clock, const std::function<bool()>& pred,
                    std::chrono::milliseconds step = 250ms) const {
        return alpacacore::test::step_until(clock, pred, {.step = step, .limit = 10min, .rendezvous = 20s});
    }

private:
    std::atomic<std::thread::id> id_{};
    std::atomic<bool> finished_{false};
};

}  // namespace

// #3739: that GOTO may still move the mount, although the handset reported it done and the driver has given up on it.
TEST_CASE("SynScan V3 - a 16-bit GOTO that never came to rest is stopped by the next Connect after a lost link",
          "[synscan][telescope][async][link-lost][goto-safety]") {
    const bool lost = GENERATE(true, false);  // else a Disconnect and Connect over the working link
    CAPTURE(lost);
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = make_v3_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);
    st->drift_counts.store(4);  // about 79 arcsec per 16-bit read: the mount never holds still
    SlewBodyThread body;
    body.install(*driver);
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(5.5, 20.0));
    REQUIRE(body.step_until(clock, [&] { return read_slewing(*driver) != SlewingRead::True; }));
    REQUIRE(read_slewing(*driver) == SlewingRead::Threw);
    st->drift_counts.store(0);
    if (lost) {
        server.reset_connections();
        alpacacore::vendor::synscan::poll_status_now_for_testing(*driver);
        REQUIRE_FALSE(driver->get_connected());
    } else {
        driver->set_connected(false);
    }
    const int stops = st->command_count('M');
    alpacacore::test::call_stepping(clock, [&] { driver->set_connected(true); });
    REQUIRE(driver->get_connected());
    CHECK(st->command_count('M') == stops + (lost ? 1 : 0));
    driver->set_connected(false);
}

// The deadline stop's tracking restore is written through to the frame, so a poll that sampled the handset's mode
// during the RA stop (0) cannot leave Tracking false. The restore sends the mode the driver held at its turn.
TEST_CASE("SynScan async - a deadline stop that restores tracking writes the mode through to the frame (#2412)",
          "[synscan][telescope][async][slewfailure][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    st->tracking_mode.store(2);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    SlewBodyThread body;  // steps only while the slew body waits on the clock
    auto driver = connect_with_hanging_goto(*st, server, clock);
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);
    body.install(*driver);

    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(5.5, 20.0));
    REQUIRE(wait_until([&] { return st->goto_count.load() > 0; }, 5s));
    const auto started = clock.now();
    REQUIRE(body.step_until(
        clock, [&] { return clock.now() - started >= kSlewDeadline - std::chrono::seconds(3); },
        std::chrono::seconds(1)));
    st->tracking_mode.store(0);  // the keypad turned tracking off; the driver's cache keeps mode 2
    poll_believing_the_keypad(*st, *driver);
    REQUIRE_FALSE(driver->get_tracking());
    REQUIRE(body.step_until(clock, [&] { return read_slewing(*driver) != SlewingRead::True; }, 50ms));
    CHECK(st->tracking_mode.load() == 2);
    CHECK(driver->get_tracking());  // no poll has run since the stop
    driver->set_connected(false);
}

// With tracking off in the cache the deadline stop restores nothing, so it publishes no mode either.
TEST_CASE("SynScan async - a deadline stop with tracking off leaves the tracking mode in the frame alone (#2412)",
          "[synscan][telescope][async][slewfailure][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    SlewBodyThread body;  // steps only while the slew body waits on the clock
    auto driver = connect_with_hanging_goto(*st, server, clock);
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);
    body.install(*driver);

    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(5.5, 20.0));
    REQUIRE(wait_until([&] { return st->goto_count.load() > 0; }, 5s));
    REQUIRE_NOTHROW(driver->set_tracking(false));
    const auto started = clock.now();
    REQUIRE(body.step_until(
        clock, [&] { return clock.now() - started >= kSlewDeadline - std::chrono::seconds(3); },
        std::chrono::seconds(1)));
    st->tracking_mode.store(2);  // the keypad turned tracking back on
    poll_believing_the_keypad(*st, *driver);
    REQUIRE(driver->get_tracking());
    const int tracking_writes = st->command_count('T');
    REQUIRE(body.step_until(clock, [&] { return read_slewing(*driver) != SlewingRead::True; }, 50ms));
    CHECK(st->command_count('T') == tracking_writes);
    CHECK(driver->get_tracking());  // no poll has run since the stop
    driver->set_connected(false);
}

TEST_CASE("SynScan async - a GOTO the mount never starts is stopped and its tracking mode and hold are restored",
          "[synscan][telescope][async][slewfailure][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    st->tracking_mode.store(2);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    SlewBodyThread body;
    auto driver = connect_with_unstarted_goto(*st, server, clock);
    body.install(*driver);

    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(5.5, 20.0));
    REQUIRE(wait_until([&] { return st->goto_count.load() > 0; }, 5s));
    REQUIRE(body.step_until(clock, [&] { return read_slewing(*driver) != SlewingRead::True; }));

    std::string message;
    CHECK(read_slewing(*driver, &message) == SlewingRead::Threw);
    CHECK(message == "GOTO not confirmed: the mount never started moving; the mount was stopped");
    CHECK(st->tracking_mode.load() == 2);
    // The 8 s window armed at dispatch ends with the failure, so the stopped mount is not counted as slewing.
    CHECK_NOTHROW(driver->pulse_guide(0, 100));
    driver->set_connected(false);
}

// #4029: nothing steps the clock after the stop, so its check cannot verify it before the client disconnects.
TEST_CASE("SynScan async - a Disconnect during the check of a failed GOTO's stop leaves the stop to the next Connect",
          "[synscan][telescope][async][slewfailure][goto-safety]") {
    const bool starts = GENERATE(true, false);  // a GOTO past its deadline, or one that the mount never starts
    CAPTURE(starts);
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    SlewBodyThread body;
    auto driver =
        starts ? connect_with_hanging_goto(*st, server, clock) : connect_with_unstarted_goto(*st, server, clock);
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);
    body.install(*driver);
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(5.5, 20.0));
    REQUIRE(wait_until([&] { return st->goto_count.load() > 0; }, 5s));
    REQUIRE(body.step_until(clock, [&] { return st->command_count('M') > 0; }, std::chrono::seconds(1)));
    driver->set_connected(false);
    REQUIRE(st->command_count('M') == 1);
    alpacacore::test::call_stepping(clock, [&] { driver->set_connected(true); });  // it checks the stop itself
    CHECK(st->command_count('M') == 2);
    driver->set_connected(false);
}

// #4029: the same for the stop of a GOTO whose replacement could not start. That check runs on the caller's thread.
TEST_CASE("SynScan async - a Disconnect during the check of a refused start's stop leaves the stop to the next Connect",
          "[synscan][telescope][async][slewfailure][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = connect_with_hanging_goto(*st, server, clock);
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(5.5, 20.0));
    REQUIRE(wait_until([&] { return st->goto_count.load() > 0; }, 5s));
    alpacacore::vendor::synscan::seams_for_testing(*driver).slew_spawn.set(
        [](const std::function<void()>&) -> std::thread {
            throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
        });
    std::atomic<std::thread::id> caller{};
    auto refused = std::async(std::launch::async, [&] {
        caller = std::this_thread::get_id();
        return alpacacore::test::error_code_of([&] { driver->slew_to_coordinates_async(5.6, 21.0); });
    });
    CHECK(wait_until([&] { return st->command_count('M') > 0; }, 5s));  // no REQUIRE: the call waits on the clock
    // The check's wait ends while the driver is closing, so it reads nothing and the refused call lets the Disconnect
    // go on. No step before that: it would let the check read and verify the stop.
    std::atomic<bool> hook_done{false};
    std::atomic<bool> woken{false};
    alpacacore::vendor::synscan::seams_for_testing(*driver).closing.set([&] {
        if (clock.wait_for_waiter_thread(caller.load(), 5s)) {
            clock.advance(alpacacore::util::kStopVerifyPollInterval);
            woken = refused.wait_for(5s) == std::future_status::ready;
        }
        hook_done = true;
    });
    auto disconnect = std::async(std::launch::async, [&] { driver->set_connected(false); });
    CHECK(wait_until([&] { return hook_done.load(); }, 20s));  // no other step before the hook's own
    const auto ended = [&] {
        return refused.wait_for(0s) == std::future_status::ready &&
               disconnect.wait_for(0s) == std::future_status::ready;
    };
    CHECK(clock.drain_until(ended, 250ms, 20s));
    disconnect.get();
    alpacacore::vendor::synscan::seams_for_testing(*driver).closing.set({});
    CHECK(woken.load());
    CHECK(refused.get() != 0);
    const int stops = st->command_count('M');
    alpacacore::test::call_stepping(clock, [&] { driver->set_connected(true); });  // it checks the stop itself
    CHECK(st->command_count('M') == stops + 1);
    driver->set_connected(false);
}

// #4029, #4115: the client sends AbortSlew again after the last read of the first one's check, and before that check
// notes its verdict.
TEST_CASE("SynScan async - a verified stop leaves the stop of a newer AbortSlew owed (#4115)",
          "[synscan][telescope][async][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = connect_with_hanging_goto(*st, server, clock);
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(5.5, 20.0));
    REQUIRE(wait_until([&] { return st->goto_count.load() > 0; }, 5s));
    std::atomic<int> reads{0};
    std::atomic<bool> aborted{false};
    alpacacore::vendor::synscan::seams_for_testing(*driver).stop_state_read.set([&] {
        // The first read after kStillSampleSpacing (two poll intervals) verifies the stop.
        if (++reads == 3) aborted = alpacacore::test::error_code_of([&] { driver->abort_slew(); }) == 0;
    });
    REQUIRE_NOTHROW(driver->abort_slew());
    const bool done =
        advance_until(clock, [&] { return aborted.load(); }, alpacacore::util::kStopVerifyPollInterval, 40);
    driver->set_connected(false);
    alpacacore::vendor::synscan::seams_for_testing(*driver).stop_state_read.set({});
    REQUIRE(done);
    const int stops = st->command_count('M');
    REQUIRE(stops == 2);
    alpacacore::test::call_stepping(clock, [&] { driver->set_connected(true); });
    CHECK(st->command_count('M') == stops + 1);
    driver->set_connected(false);
}

// #4029: the next Connect would stop a GOTO that another client started since.
TEST_CASE("SynScan AbortSlew - a stop that fails with the mount at rest is not sent by the next Connect (#4029)",
          "[synscan][telescope][goto-safety]") {
    const bool sent_again = GENERATE(false, true);
    CAPTURE(sent_again);
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = connect_with_hanging_goto(*st, server, clock);
    {
        alpacacore::test::SendFaultGuard<alpacacore::vendor::synscan::SynScanProtocolWrapper> fault(
            EHOSTUNREACH, [](const std::string& command) { return command.rfind('M', 0) == 0; });
        fault.arm();
        REQUIRE(alpacacore::test::error_code_of([&] { driver->abort_slew(); }) != 0);
        if (!sent_again) driver->set_connected(false);
    }
    if (sent_again) {
        alpacacore::test::call_stepping(clock, [&] { driver->abort_slew(); });
        driver->set_connected(false);
    }
    const int stops = st->command_count('M');
    CHECK(stops == (sent_again ? 1 : 0));
    alpacacore::test::call_stepping(clock, [&] { driver->set_connected(true); });
    CHECK(st->command_count('M') == stops);
    driver->set_connected(false);
}

// #4029: a GOTO that never went out does not replace the motion that the AbortSlew before it was to stop.
TEST_CASE("SynScan async - a GOTO that never goes out leaves the stop before it to the next Connect (#4029)",
          "[synscan][telescope][async][slewfailure][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = connect_with_hanging_goto(*st, server, clock);
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(5.5, 20.0));
    REQUIRE(wait_until([&] { return st->goto_count.load() > 0; }, 5s));
    REQUIRE_NOTHROW(driver->abort_slew());  // no check verifies it: the clock stands
    {
        alpacacore::test::SendFaultGuard<alpacacore::vendor::synscan::SynScanProtocolWrapper> fault(
            EHOSTUNREACH, [](const std::string& command) { return command.rfind('r', 0) == 0; });
        fault.arm();
        REQUIRE_NOTHROW(driver->slew_to_coordinates_async(5.6, 21.0));
        REQUIRE(wait_until([&] { return fault.failed() > 0; }, 5s));
        driver->set_connected(false);
    }
    const int stops = st->command_count('M');
    alpacacore::test::call_stepping(clock, [&] { driver->set_connected(true); });  // it checks the stop itself
    CHECK(st->command_count('M') == stops + 1);
    driver->set_connected(false);
}

TEST_CASE("SynScan async - a tracking restore that fails after an unstarted or timed-out GOTO stays owed and is logged",
          "[synscan][telescope][async][slewfailure][goto-safety]") {
    const bool timed_out = GENERATE(false, true);
    const std::string expected =
        timed_out ? "tracking restore after slew timeout failed" : "tracking restore after unstarted GOTO failed";
    std::atomic<int> logged{0};
    const alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Error,
                                             [&](alpacacore::logging::LogLevel, std::string_view message) {
                                                 if (message.starts_with(expected)) ++logged;
                                             });
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    SlewBodyThread body;  // steps only while the slew body waits: the paused poll alone would let the clock run ahead
    auto driver =
        timed_out ? connect_with_hanging_goto(*st, server, clock) : connect_with_unstarted_goto(*st, server, clock);
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);
    body.install(*driver);

    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(5.5, 20.0));
    REQUIRE(wait_until([&] { return st->goto_count.load() > 0; }, 5s));
    st->reject_tracking.store(true);
    const auto ended = [&] { return read_slewing(*driver) != SlewingRead::True; };
    if (timed_out) {
        const auto started = clock.now();
        REQUIRE(body.step_until(
            clock, [&] { return clock.now() - started >= kSlewDeadline - std::chrono::seconds(3); },
            std::chrono::seconds(1)));
        alpacacore::vendor::synscan::poll_status_now_for_testing(*driver);  // a fresh frame for the Tracking read below
        REQUIRE(body.step_until(clock, ended, 50ms));
    } else {
        REQUIRE(body.step_until(clock, ended));
    }
    st->reject_tracking.store(false);
    CHECK(logged.load() == 1);
    CHECK_FALSE(driver->get_tracking());  // the restore is owed, and the frame still says tracking
    driver->set_connected(false);
}

// A stop that failed leaves the mount possibly moving: nothing is read back to verify it.
TEST_CASE("SynScan GOTO - an unconfirmed start whose stop fails reads nothing back",
          "[synscan][telescope][goto-safety][send-fault]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    SlewBodyThread body;
    auto driver = connect_with_unstarted_goto(*st, server, clock);
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);
    body.install(*driver);
    std::atomic<bool> stop_failed{false};
    std::atomic<int> reads_after{0};
    SynScanSendFault fault(EHOSTUNREACH, [&](const std::string& command) {
        if (!body.on_body_thread()) return false;
        if (is_stop_command(command)) {
            stop_failed = true;
            return true;
        }
        if (stop_failed && (command == "L" || command == "e")) ++reads_after;
        return false;
    });
    fault.arm();

    driver->slew_to_coordinates_async(5.5, 20.0);
    REQUIRE(wait_until([&] { return st->goto_count.load() == 1; }, 5s));
    REQUIRE(body.step_until(clock, [&] { return read_slewing(*driver) == SlewingRead::Threw; }));

    std::string message;
    REQUIRE(read_slewing(*driver, &message) == SlewingRead::Threw);
    CHECK(message.find("stopping it failed: ") != std::string::npos);
    CHECK(reads_after.load() == 0);
    fault.disarm();
    driver->set_connected(false);
}

// The verification of a stop ends at a disconnect before it sends its next read, as well as between its two reads.
TEST_CASE("SynScan disconnect - a Disconnect while the stop of an unconfirmed start waits to be verified sends no read",
          "[synscan][telescope][goto-safety][send-fault]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    SlewBodyThread body;
    auto driver = connect_with_unstarted_goto(*st, server, clock);
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);
    body.install(*driver);
    std::atomic<bool> closing{false};
    std::atomic<int> late_reads{0};
    SynScanSendFault observe(EHOSTUNREACH, [&](const std::string& command) {
        if (body.on_body_thread() && closing && (command == "L" || command == "e")) ++late_reads;
        return false;
    });
    observe.arm();
    alpacacore::vendor::synscan::seams_for_testing(*driver).closing.set([&] {
        closing = true;
        // The verifier's wait ends with the driver closing: it must not read.
        if (clock.wait_for_waiter_thread(body.id(), 5s)) {
            clock.advance(250ms);
            clock.wait_for_woken_settled(5s);
        }
    });

    driver->slew_to_coordinates_async(5.5, 20.0);
    REQUIRE(wait_until([&] { return st->goto_count.load() == 1; }, 5s));
    REQUIRE(body.step_until(clock, [&] { return st->command_count('M') >= 1; }));
    std::atomic<bool> disconnected{false};
    std::jthread disconnect([&] {
        driver->set_connected(false);
        disconnected = true;
    });
    // No step before the closing hook has run: a step before it can wake the verifier for an ordinary read, decided
    // while the driver was not yet closing, that reaches the wire after `closing` is set and counts as late (#3274).
    // The hook's own step is the one that wakes the verifier.
    const bool hook_ran = wait_until([&] { return closing.load(); }, 10s);
    const bool closed = clock.drain_until([&] { return disconnected.load(); }, 250ms, 10s);
    disconnect.join();
    alpacacore::vendor::synscan::seams_for_testing(*driver).closing.set({});
    CHECK(hook_ran);
    CHECK(closed);
    CHECK(closing.load());
    CHECK(late_reads.load() == 0);
}

// The same for the stop of a Park that ran past its deadline.
// Falsified by: synscan_telescope_driver.cpp verify_stop_locked() without its `closing_.load()` check (the check reads
// the mount after the Disconnect has begun).
TEST_CASE("SynScan disconnect - a Disconnect while the stop of a failed Park waits to be verified sends no read",
          "[synscan][telescope][goto-safety][send-fault][issue3371]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    SlewBodyThread body;
    auto driver = connect_with_hanging_goto(*st, server, clock);
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);
    body.install(*driver);
    std::atomic<bool> closing{false};
    std::atomic<bool> woken{false};
    std::atomic<int> late_reads{0};
    SynScanSendFault observe(EHOSTUNREACH, [&](const std::string& command) {
        if (body.on_body_thread() && closing && (command == "L" || command == "e")) ++late_reads;
        return false;
    });
    observe.arm();
    alpacacore::vendor::synscan::seams_for_testing(*driver).closing.set([&] {
        closing = true;
        // The check's wait ends with the driver closing: it must not read.
        if (clock.wait_for_waiter_thread(body.id(), 5s)) {
            clock.advance(alpacacore::util::kStopVerifyPollInterval);
            woken = clock.wait_for_woken_settled(5s);
        }
    });

    REQUIRE_NOTHROW(driver->park());
    REQUIRE(wait_until([&] { return st->goto_count.load() > 0; }, 5s));
    REQUIRE(body.step_until(clock, [&] { return st->command_count('M') >= 1; }, std::chrono::seconds(1)));
    std::atomic<bool> disconnected{false};
    std::jthread disconnect([&] {
        driver->set_connected(false);
        disconnected = true;
    });
    const bool hook_ran = wait_until([&] { return closing.load(); }, 10s);  // no step before the hook's own
    const bool closed = clock.drain_until([&] { return disconnected.load(); }, 250ms, 10s);
    disconnect.join();
    alpacacore::vendor::synscan::seams_for_testing(*driver).closing.set({});
    CHECK(hook_ran);
    CHECK(woken.load());
    CHECK(closed);
    CHECK(late_reads.load() == 0);
}

// A blocking slew has no thread of its own to cancel, so only the ownership check ends its verification when an
// AbortSlew takes the mount over.
TEST_CASE("SynScan SlewToCoordinates - an AbortSlew during the timeout stop of a blocking slew takes the mount over",
          "[synscan][telescope][slewfailure][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = connect_with_hanging_goto(*st, server, clock);
    std::atomic<bool> done{false};
    std::string thrown;
    std::thread caller([&] {
        try {
            driver->slew_to_coordinates(5.5, 20.0);
        } catch (const alpacacore::AlpacaException& ex) {
            thrown = ex.what();
        }
        done = true;
    });
    const auto caller_id = caller.get_id();
    // 1 s steps from the caller's first wait, until its timeout stop has gone out and its verifier sleeps. Each step
    // waits for the poll as well as the caller, or a poll that runs late lets the link look stale.
    const bool stopped =
        alpacacore::test::wait_for_caller(clock, caller_id, [&] { return done.load(); }) &&
        advance_until(
            clock, [&] { return st->command_count('M') >= 1 && clock.wait_for_waiter_thread(caller_id, 0ms); }, 1s);
    std::string abort_error;  // kept until the caller is joined: an exception here would leave its thread joinable
    if (stopped) {
        try {
            alpacacore::test::abort_slew_stepping(clock, *driver);
        } catch (const std::exception& ex) {
            abort_error = ex.what();
        }
    }
    alpacacore::test::join_or_abort(caller, [&] { return done.load(); }, clock, 1s);
    REQUIRE(stopped);
    CHECK(abort_error == "");
    // The abort took the mount: the blocking slew ends as superseded, not as a timeout of its own.
    CHECK(thrown == "Slew superseded by a concurrent motion command");
    CHECK(read_slewing(*driver) == SlewingRead::False);
    driver->set_connected(false);
}

// An AbortSlew that claims the mount while an unconfirmed start's body waits for its wire turn sends the only stop.
TEST_CASE("SynScan deadline - AbortSlew claims the stop of an unconfirmed start before it is sent",
          "[synscan][telescope][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    alpacacore::test::Latch stop_ticket;
    SlewBodyThread body;
    std::atomic<bool> queued{false};
    auto driver = connect_with_unstarted_goto(*st, server, clock);
    body.install(*driver);
    alpacacore::vendor::synscan::seams_for_testing(*driver).wire_turn_wait.set([&] {
        if (!st->goto_count.load()) return;
        if (body.on_body_thread() && !queued.exchange(true)) {
            stop_ticket.block();  // the body has its ticket for the stop but has not sent it
        } else {
            stop_ticket.release();
        }
    });
    driver->slew_to_coordinates_async(5.5, 20.0);
    REQUIRE(wait_until([&] { return st->goto_count.load() == 1; }, 5s));
    REQUIRE(body.step_until(clock, [&] { return queued.load(); }));
    alpacacore::test::abort_slew_stepping(clock, *driver);
    alpacacore::vendor::synscan::seams_for_testing(*driver).wire_turn_wait.set({});
    CHECK_FALSE(driver->get_slewing());
    driver->set_connected(false);
    CHECK(st->command_count('M') == 1);
}

// #2412: a rate command that threw may still have reached the handset, which then moves the axis. The driver cannot
// know, so it fails closed: the axis keeps reading as moving and the 60 s bound watches it. Every send fails on a live
// link (the host is unreachable, not hung up), so the bound's stops fail and its status reads cannot verify them.
TEST_CASE("SynScan MoveAxis - a start that threw is still bounded", "[synscan][telescope][goto-safety][send-fault]") {
    MoveAxisBoundRig rig;
    SynScanSendFault fault(EHOSTUNREACH, [](const std::string&) { return true; });
    fault.arm();
    // Dec: an RA start reads the tracking mode first, and that read does not go through a rate command.
    CHECK_THROWS_AS(rig.driver->move_axis(1, 1.0), alpacacore::AlpacaException);
    CHECK(rig.driver->get_connected());
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (rig.bound_thread.load() == std::thread::id{} && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    REQUIRE(rig.bound_thread.load() != std::thread::id{});  // the bound watches the axis
    REQUIRE(rig.clock.wait_for_waiter_thread(rig.bound_thread.load(), std::chrono::seconds(5)));
    rig.advance(std::chrono::seconds(65));
    CHECK(rig.warns.load() == 4);  // at 60 s it tried the axis's stop 3 times (each send failed), then kept the failure
    fault.disarm();
}

// The cap that watches a start whose rate command threw runs its own full time limit from that moment.
TEST_CASE("SynScan MoveAxis - a start that threw is stopped at 60 s and not before",
          "[synscan][telescope][goto-safety][send-fault]") {
    MoveAxisBoundRig rig;
    {
        SynScanSendFault fault(EHOSTUNREACH, [](const std::string&) { return true; });
        fault.arm();
        CHECK_THROWS_AS(rig.driver->move_axis(1, 1.0), alpacacore::AlpacaException);
        fault.disarm();
    }
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (rig.bound_thread.load() == std::thread::id{} && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    REQUIRE(rig.bound_thread.load() != std::thread::id{});
    REQUIRE(rig.clock.wait_for_waiter_thread(rig.bound_thread.load(), std::chrono::seconds(5)));
    rig.advance(std::chrono::seconds(59));
    CHECK(rig.stops(kDecMotor) == 0);
    rig.advance(std::chrono::seconds(2));
    CHECK(rig.stops(kDecMotor) == kStopCommands);
}

// An AbortSlew ends the jog caps: a cap that outlived it would wake at its deadline and read the mount for nothing.
TEST_CASE("SynScan MoveAxis - an AbortSlew ends the cap so it sends nothing at its deadline",
          "[synscan][telescope][goto-safety][send-fault]") {
    const int axis = GENERATE(0, 1);
    MoveAxisBoundRig rig;
    std::atomic<int> cap_sends{0};
    SynScanSendFault observe(EHOSTUNREACH, [&](const std::string&) {
        if (std::this_thread::get_id() == rig.bound_thread.load()) ++cap_sends;
        return false;
    });
    observe.arm();
    rig.start_move(axis);
    rig.call_parked([&] { rig.driver->abort_slew(); });
    rig.advance(std::chrono::seconds(65));
    observe.disarm();
    CHECK(cap_sends.load() == 0);
}

// #3921: the stops of an AbortSlew go out blind, so only the stop check can end the cap. The mount moves on through
// every stop of the check; AbortSlew sends fixed-rate stops, so the variable-rate ones are the cap's.
TEST_CASE("SynScan MoveAxis - an AbortSlew the mount ignores leaves the cap running",
          "[synscan][telescope][goto-safety]") {
    MoveAxisBoundRig rig;
    rig.start_move(0);
    rig.st->drift_counts.store(2000);
    REQUIRE_NOTHROW(rig.call_parked([&] { rig.driver->abort_slew(); }));
    SECTION("until its deadline") {
        rig.advance(std::chrono::seconds(20));
        std::string message;
        CHECK(read_slewing(*rig.driver, &message) == SlewingRead::Threw);
        CHECK(message == kStopNotVerified);
        CHECK(rig.stops(kRaMotor) == 0);
    }
    SECTION("also behind a slew that got no thread and whose own stop is not verified") {
        sc_bound::seams_for_testing(*rig.driver).slew_spawn.set([](const std::function<void()>&) -> std::thread {
            throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
        });
        CHECK_THROWS(rig.call_parked([&] { rig.driver->slew_to_coordinates_async(5.5, 20.0); }));
        CHECK(rig.stops(kRaMotor) == 0);
    }
    rig.st->drift_counts.store(0);
    rig.advance(std::chrono::seconds(61));
    CHECK(rig.stops(kRaMotor) == kStopCommands);
}

// The same after a newer MoveAxis on the other axis, which ends the stop check. The client asked for this stop before,
// so the cap that sends it has no news for Slewing (#3921).
// Falsified by: synscan_telescope_driver.cpp abort_slew() without the loop that writes cap_explained_move_id_ (Slewing
// raises "MoveAxis on axis 0 ran 60 s").
TEST_CASE("SynScan MoveAxis - the cap that stops an axis after an ignored AbortSlew has no news for Slewing (#3921)",
          "[synscan][telescope][goto-safety]") {
    MoveAxisBoundRig rig;
    rig.start_move(0);
    rig.st->drift_counts.store(2000);
    REQUIRE_NOTHROW(rig.call_parked([&] { rig.driver->abort_slew(); }));
    rig.st->drift_counts.store(0);
    rig.start_move(1);
    REQUIRE_NOTHROW(rig.driver->move_axis(1, 0.0));
    CHECK(read_slewing(*rig.driver) == SlewingRead::True);  // the RA axis: no check has verified its stop
    rig.advance(std::chrono::seconds(65));
    CHECK(rig.stops(kRaMotor) == kStopCommands);
    CHECK(read_slewing(*rig.driver) == SlewingRead::False);
}

namespace {

// The time limit of `axis` runs out, and the mount moves on through its stops, until Slewing raises the failure.
void run_into_ignored_limit(MoveAxisBoundRig& rig, int axis) {
    rig.start_move(axis);
    (axis == 0 ? rig.st->drift_counts : rig.st->drift_dec_counts).store(2000);
    rig.advance(std::chrono::seconds(70));
    REQUIRE(rig.stops(axis == 0 ? kRaMotor : kDecMotor) >= kStopCommands);
    std::string message;
    REQUIRE(read_slewing(*rig.driver, &message) == SlewingRead::Threw);
    REQUIRE(message.find(kStopNotVerified) != std::string::npos);
}

// How often a Disconnect and the Connect after it send the stop of the last session ("M", then both axes).
std::ptrdiff_t relink_stops_of_reconnect(MoveAxisBoundRig& rig) {
    const auto cancels = [&] {
        const auto sent = rig.st->command_snapshot();
        return std::count(sent.begin(), sent.end(), "M");
    };
    const auto connect = [&rig](bool on) {
        REQUIRE_NOTHROW(alpacacore::test::call_stepping(rig.clock, [&] { rig.driver->set_connected(on); }));
        REQUIRE(rig.driver->get_connected() == on);
    };
    connect(false);
    rig.st->drift_counts.store(0);
    rig.st->drift_dec_counts.store(0);
    const auto before = cancels();
    connect(true);
    return cancels() - before;
}

}  // namespace

// #4029: the mount ignored the stop of the time limit, so it can ignore the one of the Disconnect too. A MoveAxis that
// cannot be sent gives the axis a new limit, but does not verify the stop of the old one.
// Falsified by: synscan_telescope_driver.cpp move_axis() without a write to unverified_limit_move_id_ (the one after a
// send that threw, or the one after a renewal that lost its claim).
TEST_CASE("SynScan MoveAxis - a limit stop the mount ignored stays owed after a MoveAxis that cannot be sent (#4029)",
          "[synscan][telescope][goto-safety][send-fault]") {
    enum class Lost : std::uint8_t { Stop, Renewal, ClaimOfRenewal };
    const int axis = GENERATE(0, 1);
    const auto lost = GENERATE(Lost::Stop, Lost::Renewal, Lost::ClaimOfRenewal);
    CAPTURE(axis, lost);
    MoveAxisBoundRig rig;
    run_into_ignored_limit(rig, axis);
    if (lost == Lost::ClaimOfRenewal) {
        auto& wire_turn_wait = sc_bound::seams_for_testing(*rig.driver).wire_turn_wait;
        wire_turn_wait.set([&] { sc_bound::cancel_motion_for_testing(*rig.driver); });
        REQUIRE_NOTHROW(rig.call_parked([&] { rig.driver->move_axis(axis, 1.0); }));
        wire_turn_wait.set({});
    } else {
        const double rate = lost == Lost::Stop ? 0.0 : 1.0;
        SynScanSendFault fault(EHOSTUNREACH, [](const std::string& c) { return c[0] == 'P'; });
        fault.arm();
        for (int n = 0; n < 2; ++n) {
            CHECK_THROWS_AS(rig.call_parked([&] { rig.driver->move_axis(axis, rate); }), alpacacore::AlpacaException);
        }
        REQUIRE(fault.failed() == 2);
    }
    REQUIRE(rig.driver->get_connected());
    CHECK(relink_stops_of_reconnect(rig) == 1);
}

// Falsified by: synscan_telescope_driver.cpp limit_stop_unverified_locked() without its move id comparison (every later
// MoveAxis of the axis is owed).
TEST_CASE("SynScan MoveAxis - a MoveAxis that was sent ends what an ignored limit stop left owed (#4029)",
          "[synscan][telescope][goto-safety][send-fault]") {
    const int axis = GENERATE(0, 1);
    const bool renewed = GENERATE(false, true);
    CAPTURE(axis, renewed);
    MoveAxisBoundRig rig;
    run_into_ignored_limit(rig, axis);
    {
        SynScanSendFault fault(EHOSTUNREACH, [](const std::string& c) { return c[0] == 'P'; });
        fault.arm();
        CHECK_THROWS_AS(rig.call_parked([&] { rig.driver->move_axis(axis, 0.0); }), alpacacore::AlpacaException);
        REQUIRE(fault.failed() == 1);
    }
    rig.st->drift_counts.store(0);
    rig.st->drift_dec_counts.store(0);
    if (renewed) rig.start_move(axis);
    if (!renewed) {
        REQUIRE_NOTHROW(rig.call_parked([&] { rig.driver->move_axis(axis, 0.0); }));
        rig.advance(std::chrono::seconds(12));  // #4408: the mount can ignore this stop too, until polls show rest
    }
    CHECK(relink_stops_of_reconnect(rig) == 0);
}

// The time limit of RA ends after the one of Dec, whose stop the mount ignored. RA's stop lands, but Dec may still
// move: Slewing keeps saying so.
TEST_CASE("SynScan MoveAxis - a limit stop that lands keeps the failure of the other axis (#3921)",
          "[synscan][telescope][goto-safety]") {
    MoveAxisBoundRig rig;
    rig.start_move(1);
    rig.advance(std::chrono::seconds(20));
    rig.start_move(0);
    rig.st->drift_dec_counts.store(2000);
    rig.advance(std::chrono::seconds(50));
    std::string message;
    REQUIRE(read_slewing(*rig.driver, &message) == SlewingRead::Threw);
    REQUIRE(message.find(kStopNotVerified) != std::string::npos);
    REQUIRE(rig.stops(kRaMotor) == 0);
    rig.advance(std::chrono::seconds(20));
    CHECK(rig.stops(kRaMotor) == kStopCommands);
    message.clear();
    CHECK(read_slewing(*rig.driver, &message) == SlewingRead::Threw);
    CHECK(message.find(kStopNotVerified) != std::string::npos);
}

// A cap whose deadline falls inside the AbortSlew's stop check stops its axis again, and leaves the outcome to the
// check: Slewing raises nothing for a stop that lands (#3921).
TEST_CASE("SynScan MoveAxis - a cap that ends during an AbortSlew's stop check raises nothing",
          "[synscan][telescope][goto-safety]") {
    MoveAxisBoundRig rig;
    rig.start_move(0);
    rig.start_move(1);
    rig.advance(std::chrono::seconds(59));
    rig.st->drift_dec_counts.store(2000);  // RA stands still, so its cap ends first
    REQUIRE_NOTHROW(rig.call_parked([&] { rig.driver->abort_slew(); }));
    for (int second = 0; second < 2; ++second) {  // the check gives up after 3 s
        rig.advance(std::chrono::seconds(1));
        CHECK(read_slewing(*rig.driver) == SlewingRead::True);
    }
    CHECK(rig.stops(kRaMotor) == kStopCommands);
    rig.st->drift_dec_counts.store(0);
    rig.advance(std::chrono::seconds(10));
    CHECK(read_slewing(*rig.driver) == SlewingRead::False);
}

// The same with a tracking restore that fails: the AbortSlew's check verifies at 60.25 s and ends the cap before the
// cap's own check does, and the RA motor stands still under the cached mode (#3921).
TEST_CASE("SynScan MoveAxis - a cap stop during an AbortSlew's stop check whose restore failed leaves Tracking false",
          "[synscan][telescope][goto-safety]") {
    MoveAxisBoundRig rig;
    rig.start_move(0);
    rig.advance(std::chrono::milliseconds(59500));
    REQUIRE_NOTHROW(rig.call_parked([&] { rig.driver->abort_slew(); }));
    REQUIRE(rig.driver->get_tracking());
    rig.st->reject_tracking.store(true);
    rig.advance(std::chrono::seconds(1));
    CHECK(rig.stops(kRaMotor) == kStopCommands);
    CHECK(read_slewing(*rig.driver) == SlewingRead::False);  // the AbortSlew's check has verified the stop
    CHECK_FALSE(rig.driver->get_tracking());
    rig.advance(std::chrono::seconds(10));
    CHECK_FALSE(rig.driver->get_tracking());
}

// A blocking GOTO ends the jog it replaces and with it the jog's cap: the old cap body must not wake at its deadline
// and read the mount.
TEST_CASE("SynScan MoveAxis - a blocking slew ends the cap of the jog it replaced",
          "[synscan][telescope][goto-safety][send-fault]") {
    MoveAxisBoundRig rig;
    std::atomic<int> cap_sends{0};
    SynScanSendFault observe(EHOSTUNREACH, [&](const std::string&) {
        if (std::this_thread::get_id() == rig.bound_thread.load()) ++cap_sends;
        return false;
    });
    observe.arm();
    rig.start_move(1);
    std::atomic<std::thread::id> slewer_id{};
    std::atomic<bool> slewed{false};
    std::thread slew([&] {
        slewer_id = std::this_thread::get_id();
        static_cast<void>(alpacacore::test::worker_code_of([&] { rig.driver->slew_to_coordinates(5.5, 20.0); }));
        slewed = true;
    });
    // Only while the slew sleeps on the clock, and with no status sample: a sample parks behind the landing hunt.
    const auto deadline = Clock::now() + 60s;
    while (!slewed.load() && Clock::now() < deadline) {
        if (rig.clock.wait_for_waiter_thread(slewer_id.load(), 20ms)) {
            rig.clock.advance(250ms);
            rig.clock.wait_for_woken_settled(10s);
        }
    }
    slew.join();
    REQUIRE(slewed.load());
    rig.advance(std::chrono::seconds(65));
    observe.disarm();
    CHECK(cap_sends.load() == 0);
}

// A Disconnect joins every motion slot's body (decision 0006): it does not return while a slew, a pulse or a jog cap
// body is still running. The spawn hook keeps the body's thread alive after the body, so only a join notices.
TEST_CASE("SynScan disconnect - a Disconnect waits for a running slew or pulse or cap body",
          "[synscan][telescope][goto-safety]") {
    enum class Body { Slew, Pulse, RaCap, DecCap };
    const Body kind = GENERATE(Body::Slew, Body::Pulse, Body::RaCap, Body::DecCap);
    INFO("body " << static_cast<int>(kind));
    MoveAxisBoundRig rig;
    std::promise<void> release;
    bool released = false;
    struct Release {
        std::promise<void>& promise;
        bool& released;
        ~Release() {
            if (!released) promise.set_value();
        }
    } guard{release, released};
    const auto hold = [future = release.get_future().share()](std::function<void()> body) {
        return std::thread([future, body = std::move(body)] {
            body();
            future.wait_for(std::chrono::seconds(15));
        });
    };
    switch (kind) {
        case Body::Slew:
            alpacacore::vendor::synscan::seams_for_testing(*rig.driver).slew_spawn.set(hold);
            REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(5.5, 20.0));
            break;
        case Body::Pulse:
            alpacacore::vendor::synscan::seams_for_testing(*rig.driver).pulse_spawn.set(hold);
            REQUIRE_NOTHROW(rig.driver->pulse_guide(0, 5000));
            break;
        case Body::RaCap:
        case Body::DecCap:
            alpacacore::vendor::synscan::seams_for_testing(*rig.driver).move_axis_cap_spawn.set(hold);
            REQUIRE_NOTHROW(rig.driver->move_axis(kind == Body::RaCap ? 0 : 1, 1.0));
            break;
    }
    std::atomic<bool> returned{false};
    std::thread disconnect([&] {
        rig.driver->set_connected(false);
        returned.store(true);
    });
    std::this_thread::sleep_for(std::chrono::milliseconds(300));
    const bool waited = !returned.load();
    released = true;
    release.set_value();
    disconnect.join();
    CHECK(waited);
}

// An AZ-EQ mount whose geometry the driver cannot name verifies on RA and Dec: the cap body never asks for the alt/az
// pair (the status poll does). The fake's command log does not record `z`, so the cap body's sends are counted at the
// wire.
TEST_CASE("SynScan MoveAxis - a cap stop on an AZ-EQ mount with an unknown geometry reads RA and Dec",
          "[synscan][telescope][goto-safety][send-fault]") {
    MoveAxisBoundRig rig(5);
    std::atomic<int> alt_az_reads{0};
    SynScanSendFault observe(EHOSTUNREACH, [&](const std::string& cmd) {
        if (std::this_thread::get_id() == rig.bound_thread.load() && (cmd == "z" || cmd == "Z")) ++alt_az_reads;
        return false;
    });
    observe.arm();
    rig.start_move(0);
    rig.advance(std::chrono::seconds(65));
    observe.disarm();
    CHECK(rig.stops(kRaMotor) == kStopCommands);
    CHECK(alt_az_reads.load() == 0);
}

// The same for a stop: MoveAxis(axis, 0) that threw may not have stopped the axis, so it stays watched.
TEST_CASE("SynScan MoveAxis - a stop that threw leaves the axis bounded",
          "[synscan][telescope][goto-safety][send-fault]") {
    MoveAxisBoundRig rig;
    rig.start_move(1);
    rig.advance(std::chrono::seconds(30));
    SynScanSendFault fault(EHOSTUNREACH, [](const std::string&) { return true; });
    fault.arm();
    CHECK_THROWS_AS(rig.driver->move_axis(1, 0.0), alpacacore::AlpacaException);
    CHECK(rig.driver->get_connected());
    // The failed stop started a new cap body: without this wait a loaded host runs the 65 s before the body starts.
    REQUIRE(rig.clock.wait_for_waiter_thread(rig.bound_thread.load(), std::chrono::seconds(5)));
    rig.advance(std::chrono::seconds(65));
    CHECK(rig.warns.load() == 4);  // the cap still tried the axis's stop 3 times, then kept the failure
    fault.disarm();
}

// #2818: CommandBlind, CommandBool and CommandString send only a read on the SynScan allow-list unless the device's
// "Allow raw motion commands" setting is on, whatever `raw` says. A GOTO, a motor move, a site write and a time write
// are refused with InvalidOperation before any byte goes out. The status poll sends its own reads, so the cases count
// the commands themselves, not the fake's requests.
namespace {
const std::string kRawGoto = "r12AB0500,20000500";                      // precise RA/Dec GOTO
const std::string kRawMove("P\x02\x10\x24\x09\x00\x00\x00", 8);         // RA motor, fixed-rate move at rate 9
const std::string kRawSetSite("W\x28\x00\x00\x00\x4B\x00\x00\x01", 9);  // 40 N, 75 W
const std::string kRawSetTime("H\x0C\x00\x00\x01\x01\x1A\x00\x00", 9);  // 12:00:00 1 Jan 2026 UTC

int exact_command_count(FakeSynScanHandset& st, const std::string& command) {
    const auto commands = st.command_snapshot();
    return static_cast<int>(std::count(commands.begin(), commands.end(), command));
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

TEST_CASE("SynScan Command* - motion site and time commands and a concatenated read are refused unsent",
          "[synscan][telescope][goto-safety]") {
    auto st = make_handset();
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::synscan::create_synscan_telescope(
        0, endpoint(server.port()), alpacacore::vendor::synscan::SynScanVersion::V4);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    const int gotos = st->goto_count.load();
    const int site_writes = st->command_count('W');
    const int time_writes = st->command_count('H');

    for (const auto& member : raw_command_members()) {
        for (const std::string& command : {kRawGoto, kRawMove, kRawSetSite, kRawSetTime, std::string("eM")}) {
            require_alpaca_error([&] { member(*driver, command); }, alpacacore::AlpacaError::InvalidOperation);
        }
    }
    CHECK(st->goto_count.load() == gotos);
    CHECK(exact_command_count(*st, kRawMove) == 0);
    CHECK(st->command_count('W') == site_writes);
    CHECK(st->command_count('H') == time_writes);
    driver->set_connected(false);
}

TEST_CASE("SynScan Command* - a position read on the allow-list is still answered",
          "[synscan][telescope][goto-safety]") {
    auto st = make_handset();
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::synscan::create_synscan_telescope(
        0, endpoint(server.port()), alpacacore::vendor::synscan::SynScanVersion::V4);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    CHECK(driver->command_string("e", true) == "12AB0500,20000500");
    CHECK(driver->command_string("V", false) == "042A00");
    driver->set_connected(false);
}

TEST_CASE("SynScan Command* - with Allow raw motion commands on a GOTO and a move reach the mount",
          "[synscan][telescope][goto-safety]") {
    auto st = make_handset();
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::synscan::create_synscan_telescope(
        0, endpoint(server.port()), alpacacore::vendor::synscan::SynScanVersion::V4);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    const int gotos = st->goto_count.load();
    driver->set_allow_raw_motion_commands(true);
    CHECK_NOTHROW(driver->command_blind(kRawGoto, true));
    CHECK(st->goto_count.load() == gotos + 1);
    CHECK_NOTHROW(driver->command_bool(kRawMove, false));
    CHECK(exact_command_count(*st, kRawMove) == 1);
    CHECK_NOTHROW(driver->command_blind("M", false));  // cancel the fake's GOTO
    driver->set_allow_raw_motion_commands(false);
    require_alpaca_error([&] { (void)driver->command_blind(kRawGoto, true); },
                         alpacacore::AlpacaError::InvalidOperation);
    CHECK(st->goto_count.load() == gotos + 1);
    driver->set_connected(false);
}

TEST_CASE("SynScan Command* - CommandString with Allow raw motion commands on sends a move to the mount",
          "[synscan][telescope][goto-safety]") {
    auto st = make_handset();
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::synscan::create_synscan_telescope(
        0, endpoint(server.port()), alpacacore::vendor::synscan::SynScanVersion::V4);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    driver->set_allow_raw_motion_commands(true);
    CHECK_NOTHROW(driver->command_string(kRawMove, false));
    CHECK(exact_command_count(*st, kRawMove) == 1);
    driver->set_connected(false);
}

TEST_CASE("SynScan - lost transport during an unstarted or timed-out GOTO stop stays NotConnected",
          "[synscan][telescope][goto-safety][send-fault]") {
    const bool never_started = GENERATE(false, true);
    alpacacore::test::FakeTaskClock clock;
    auto handset = make_handset(clock);
    handset->no_motion = never_started;
    handset->goto_never_ends = !never_started;
    handset->land_on_goto = !never_started;
    alpacacore::test::FakeMountServer server(handset->responder());
    REQUIRE(server.ok());
    std::atomic<std::thread::id> calling_thread{};
    SynScanSendFault lost(EPIPE, [&](const std::string& command) {
        return std::this_thread::get_id() == calling_thread.load() && command == "L" && handset->command_count('M') > 0;
    });
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, 10s));
    lost.arm();
    std::string message;
    const int code = alpacacore::test::error_code_of(
        [&] {
            alpacacore::test::call_stepping(
                clock,
                [&] {
                    calling_thread = std::this_thread::get_id();
                    driver->slew_to_coordinates(5.5, 20.0);
                },
                1s);
        },
        &message);
    CAPTURE(never_started, message);
    CHECK(lost.failed() == 1);
    CHECK(code == alpacacore::AlpacaError::NotConnected);
    CHECK_FALSE(driver->get_connected());
    CHECK(handset->command_count('M') == 1);
    driver->set_connected(false);
}

namespace {
// The driver stamps a completed position or status read on its TaskClock after releasing the wrapper lock.
// The fake handset uses the underlying clock so only the driver's receipt of a reply can hold that boundary.
class ReplyStampClock final : public alpacacore::util::TaskClock {
public:
    alpacacore::test::FakeTaskClock inner;
    std::function<void()> on_stamp;

    clock::time_point now() const override {
        const auto stamp = inner.now();
        if (on_stamp) on_stamp();
        return stamp;
    }
    bool wait_for(std::unique_lock<std::mutex>& lock, std::condition_variable& cv, std::chrono::nanoseconds timeout,
                  const std::function<bool()>& ready) override {
        return inner.wait_for(lock, cv, timeout, ready);
    }
    void sleep_for(std::chrono::nanoseconds duration) override { inner.sleep_for(duration); }
    // So wait_for_quiescent() on `inner` waits for a body that has not run yet.
    void task_started(std::thread::id thread) override { inner.task_started(thread); }
    void task_returned() override { inner.task_returned(); }
};
}  // namespace

TEST_CASE("SynScan disconnect - stop verification and the Park sample leave the next exchange unsent",
          "[synscan][telescope][goto-safety]") {
    const bool parking = GENERATE(false, true);
    ReplyStampClock clock;
    auto handset = make_handset(clock.inner);
    alpacacore::test::FakeMountServer server(handset->responder());
    REQUIRE(server.ok());
    alpacacore::test::Latch stamp;
    std::atomic<std::thread::id> operation{};
    std::atomic<bool> sent_stop{false};
    std::atomic<bool> stamp_next{false};
    std::atomic<bool> held{false};
    std::atomic<bool> closing{false};
    std::atomic<int> extra_sends{0};
    clock.on_stamp = [&] {
        if (operation.load() == std::this_thread::get_id() && stamp_next.exchange(false)) {
            held = true;
            stamp.block();
        }
    };
    SynScanSendFault observe(EHOSTUNREACH, [&](const std::string& cmd) {
        if (operation.load() != std::this_thread::get_id()) return false;
        if (cmd == (parking ? std::string("T\0", 2) : std::string("M"))) sent_stop = true;
        if (sent_stop && !held && cmd == (parking ? "e" : "L")) stamp_next = true;
        if (closing && cmd == (parking ? "z" : "e")) ++extra_sends;
        return false;
    });
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, 10s));
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);
    alpacacore::vendor::synscan::seams_for_testing(*driver).closing.set([&] {
        closing = true;
        stamp.release();
    });
    std::jthread abort;
    if (parking) {
        driver->set_park();
        alpacacore::vendor::synscan::seams_for_testing(*driver).slew_spawn.set([&](std::function<void()> body) {
            return std::thread([&, body = std::move(body)] {
                operation = std::this_thread::get_id();
                body();
            });
        });
        observe.arm();
        driver->park();
    } else {
        driver->move_axis(1, 1.0);
        // AbortSlew sends its stops and returns (#3202); the stop check runs on the slew slot, so that is the thread
        // whose exchanges are observed.
        alpacacore::vendor::synscan::seams_for_testing(*driver).slew_spawn.set([&](std::function<void()> body) {
            return std::thread([&, body = std::move(body)] {
                operation = std::this_thread::get_id();
                body();
            });
        });
        sent_stop = true;  // the stop goes out on the AbortSlew thread, before the check reads
        observe.arm();
        abort = std::jthread([&] { (void)alpacacore::test::worker_code_of([&] { driver->abort_slew(); }); });
    }
    const bool saw_read = wait_until(
        [&] {
            if (held.load()) return true;
            if (clock.inner.wait_for_waiter_thread(operation.load(), 5ms)) clock.inner.advance(250ms);
            return held.load();
        },
        10s);
    std::atomic<bool> disconnected{false};
    std::jthread disconnect([&] {
        driver->set_connected(false);
        disconnected = true;
    });
    const bool closed = clock.inner.drain_until([&] { return disconnected.load(); }, 250ms, 10s);
    if (abort.joinable()) abort.join();
    disconnect.join();
    alpacacore::vendor::synscan::seams_for_testing(*driver).closing.set({});
    REQUIRE(saw_read);
    CHECK(closed);
    CHECK(closing.load());
    CHECK(extra_sends.load() == 0);
    CHECK_FALSE(driver->get_connected());
}

// A status sample checks closing_ before each of its exchanges. The poll thread is held in the send of one command (the
// sample has passed its own check for it), the Disconnect raises closing_, and the held command's reply is read (the
// hook lifts the wrapper interrupt, which would end that read): the next exchange must stay unsent.
TEST_CASE("SynScan disconnect - a status sample abandoned by a closing Disconnect leaves the next exchange unsent",
          "[synscan][telescope][goto-safety][send-fault]") {
    // The slewing read is followed by the position read; the altaz read by the pier read, the pier by the tracking
    // read.
    const auto [held, next] =
        GENERATE(std::pair<std::string, std::string>{"L", "e"}, std::pair<std::string, std::string>{"z", "p"},
                 std::pair<std::string, std::string>{"p", "t"});
    CAPTURE(held, next);
    alpacacore::test::FakeTaskClock clock;
    auto handset = make_handset(clock);
    alpacacore::test::FakeMountServer server(handset->responder());
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, 10s));
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);
    alpacacore::test::Latch send_held;
    alpacacore::test::Latch teardown_held;
    std::atomic<std::thread::id> sampler{};
    std::atomic<bool> closing{false};
    std::atomic<bool> already_held{false};
    std::atomic<int> late_sends{0};
    SynScanSendFault observe(EHOSTUNREACH, [&](const std::string& cmd) {
        if (sampler.load() != std::this_thread::get_id()) return false;
        if (cmd == held && !already_held.exchange(true)) send_held.block();
        if (closing.load() && cmd == next) late_sends.fetch_add(1);
        return false;
    });
    observe.arm();
    alpacacore::vendor::synscan::seams_for_testing(*driver).closing.set([&] {
        closing = true;
        alpacacore::vendor::synscan::SynScanProtocolWrapper::link_holder_for_testing()->set_interrupt(false);
        teardown_held.block();
    });
    std::atomic<bool> stop_sampling{false};
    std::thread sampling([&] {
        sampler = std::this_thread::get_id();
        while (!stop_sampling.load()) {  // a slow-field read comes on every fourth sample
            try {
                alpacacore::vendor::synscan::poll_status_now_for_testing(*driver);
            } catch (const std::exception&) {  // NOLINT(bugprone-empty-catch): the abandoned sample throws
            }
            std::this_thread::sleep_for(1ms);
        }
    });
    const bool sample_held = send_held.wait_entered();
    std::thread closer([&] { driver->set_connected(false); });
    const bool closing_raised = wait_until([&] { return closing.load(); }, 5s);
    send_held.release();  // the held command goes out, its reply is read, and the sample goes on to its next check
    std::this_thread::sleep_for(300ms);
    CHECK(late_sends.load() == 0);
    stop_sampling = true;
    teardown_held.release();
    clock.drain_until([&] { return !driver->get_connected(); }, 50ms, 10s);
    closer.join();
    sampling.join();
    alpacacore::vendor::synscan::seams_for_testing(*driver).closing.set({});
    CHECK(sample_held);
    CHECK(closing_raised);
}

// The same check before a measurement's first exchange: a slew body that reads the end of its GOTO after the Disconnect
// raised closing_ (and before the teardown cancels the body) takes no sample, whose first exchange is a second `L`. The
// body is parked on the clock, with no exchange in flight, when the Disconnect runs.
TEST_CASE("SynScan disconnect - the end of GOTO measurement of a closing Disconnect sends no exchange",
          "[synscan][telescope][goto-safety][send-fault]") {
    alpacacore::test::FakeTaskClock clock;
    auto handset = make_handset(clock);
    alpacacore::test::FakeMountServer server(handset->responder());
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, 10s));
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);
    alpacacore::test::Latch teardown_held;
    std::atomic<std::thread::id> body{};
    std::atomic<bool> closing{false};
    std::atomic<bool> body_done{false};
    std::atomic<int> body_sends{0};  // every exchange the body has started, before or after closing_
    std::mutex sent_mutex;
    std::string sent_after_closing;  // the first letters of what the body sends once closing_ is raised
    SynScanSendFault observe(EHOSTUNREACH, [&](const std::string& cmd) {
        if (body.load() != std::this_thread::get_id()) return false;
        body_sends.fetch_add(1);
        if (closing.load()) {
            std::lock_guard<std::mutex> guard(sent_mutex);
            sent_after_closing += cmd.empty() ? '?' : cmd[0];
        }
        return false;
    });
    observe.arm();
    alpacacore::vendor::synscan::seams_for_testing(*driver).slew_spawn.set([&](std::function<void()> fn) {
        return std::thread([&, fn = std::move(fn)] {
            body = std::this_thread::get_id();
            fn();
            body_done = true;
        });
    });
    handset->report_slewing = true;  // the body keeps polling for the end of the GOTO
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(5.5, 20.0));
    // Past the 8 s start grace, still slewing.
    const auto began = clock.now();
    REQUIRE(wait_until(
        [&] {
            if (clock.now() - began >= 9s) return true;
            if (clock.wait_for_waiter_thread(body.load(), 10ms)) clock.advance(250ms);
            return false;
        },
        30s));
    // Two more polls, each stepped only after the body parked and left only once its exchange has started: the body
    // woke before it sent, so a wait found after that send is its next one, and no exchange is in flight at `closing`.
    for (int round = 0; round < 2; ++round) {
        const int before = body_sends.load();
        REQUIRE(clock.wait_for_waiter_thread(body.load(), 10s));
        clock.advance(250ms);
        REQUIRE(wait_until([&] { return body_sends.load() > before; }, 10s));
    }
    REQUIRE(clock.wait_for_waiter_thread(body.load(), 10s));
    alpacacore::vendor::synscan::seams_for_testing(*driver).closing.set([&] {
        // The handset first, then `closing`: an `L` counted after `closing` is always answered "over", never "slewing".
        alpacacore::vendor::synscan::SynScanProtocolWrapper::link_holder_for_testing()->set_interrupt(
            false);  // the reads answer
        handset->report_slewing = false;
        handset->no_motion = true;  // the next status read says the GOTO is over
        closing = true;
        teardown_held.block();
    });
    std::thread closer([&] { driver->set_connected(false); });
    const bool closing_raised = wait_until([&] { return closing.load(); }, 5s);
    // Step the body until it has ended, so what it sent is complete however slowly it runs.
    const bool body_ended = wait_until(
        [&] {
            if (body_done.load()) return true;
            if (clock.wait_for_waiter_thread(body.load(), 10ms)) clock.advance(250ms);
            return body_done.load();
        },
        20s);
    std::string sent;
    {
        std::lock_guard<std::mutex> guard(sent_mutex);
        sent = sent_after_closing;
    }
    CHECK(body_ended);
    CHECK(sent == "L");  // the read that finds the GOTO over, and no sample after it
    teardown_held.release();
    clock.drain_until([&] { return !driver->get_connected(); }, 50ms, 10s);
    closer.join();
    alpacacore::vendor::synscan::seams_for_testing(*driver).closing.set({});
    CHECK(closing_raised);
}

// A Disconnect that meets a connect task in flight records itself against the task, and still tears a connected
// driver down: the record only stops the task from undoing it.
TEST_CASE("SynScan disconnect - a Disconnect racing a connect task still disconnects a connected driver",
          "[synscan][telescope][async][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, 10s));
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);
    std::atomic<int> hook_calls{0};
    // The first call runs inside the Disconnect, once it holds the transition lock: the task started here is in
    // flight, queued on that lock, when the Disconnect looks for one.
    alpacacore::vendor::synscan::seams_for_testing(*driver).closing.set([&] {
        if (hook_calls.fetch_add(1) == 0) driver->connect();
    });
    driver->set_connected(false);
    CHECK_FALSE(driver->get_connected());
    alpacacore::vendor::synscan::seams_for_testing(*driver).closing.set({});
    REQUIRE(wait_until([&] { return !driver->get_connecting(); }, 10s));
    CHECK_FALSE(driver->get_connected());
}

TEST_CASE("SynScan connect - a connect task with a Disconnect recorded against it is dropped without a connect",
          "[synscan][telescope][async][goto-safety]") {
    std::atomic<int> commands{0};
    alpacacore::test::FakeMountServer server([&commands](const std::string&) -> std::string {
        commands.fetch_add(1);
        return "";  // the echo is never answered: a connect fails after its response timeout
    });
    REQUIRE(server.ok());
    alpacacore::test::FakeTaskClock clock;
    auto driver = make_driver(server.port(), clock, 500);
    std::thread first([&] {
        try {
            driver->set_connected(true);
        } catch (const std::exception&) {  // the failure under test setup, not under test
        }
    });
    REQUIRE(wait_until([&] { return commands.load() > 0; }, 5s));  // inside the echo wait, holding the lock
    // The task queues behind the first connect and has the Disconnect recorded against it.
    driver->connect();
    driver->disconnect();
    first.join();
    const int after_first = commands.load();
    REQUIRE(wait_until([&] { return !driver->get_connecting(); }, 10s));
    CHECK(commands.load() == after_first);
    CHECK(driver->get_last_connect_error().empty());
    CHECK_FALSE(driver->get_connected());
}

// The record is kept for the task's own tail when the connect it queued behind succeeds: a no-op connect must not
// consume it, or the Disconnect is lost.
TEST_CASE("SynScan connect - a Disconnect recorded against a queued connect is honoured once the first connect lands",
          "[synscan][telescope][async][goto-safety]") {
    alpacacore::test::Latch handshake;
    alpacacore::test::FakeMountServer server([&handshake](const std::string& chunk) -> std::string {
        if (chunk.empty()) return "0#";
        switch (chunk[0]) {
            case 'K':
                return std::string(1, chunk.size() > 1 ? chunk[1] : 'K') + "#";
            case 'V':
                handshake.block();
                return "042A00#";
            case 'e':
            case 'E':
            case 'z':
            case 'Z':
                return "12AB0500,20000500#";
            case 'h':
                return alpacacore::test::synscan_time_reply();
            case 'w':
                return alpacacore::test::synscan_site_reply();
            default:
                return "0#";
        }
    });
    REQUIRE(server.ok());
    alpacacore::test::FakeTaskClock clock;
    auto driver = make_driver(server.port(), clock, 5000);
    std::thread first([&] {
        try {
            driver->set_connected(true);
        } catch (const std::exception&) {  // checked through get_connected() below
        }
    });
    REQUIRE(handshake.wait_entered());
    // The task queues behind the first connect, which then lands; the Disconnect is recorded against the task.
    driver->connect();
    driver->disconnect();
    handshake.release();
    first.join();
    REQUIRE(wait_until([&] { return !driver->get_connecting(); }, 10s));
    CHECK_FALSE(driver->get_connected());
}

TEST_CASE("SynScan MoveAxis - renewing after the old cap's final sample keeps the replacement jog",
          "[synscan][telescope][goto-safety]") {
    ReplyStampClock clock;
    auto handset = make_handset(clock.inner);
    alpacacore::test::FakeMountServer server(handset->responder());
    REQUIRE(server.ok());
    alpacacore::test::Latch verdict;
    std::atomic<std::thread::id> original{};
    std::atomic<bool> sent_stop{false};
    std::atomic<int> positions{0};
    std::atomic<int> stamps_to_verdict{0};
    std::atomic<bool> at_verdict{false};
    std::atomic<bool> old_done{false};
    clock.on_stamp = [&] {
        if (std::this_thread::get_id() == original.load() && stamps_to_verdict.load() > 0 && --stamps_to_verdict == 0) {
            at_verdict = true;
            verdict.block();
        }
    };
    SynScanSendFault observe(EHOSTUNREACH, [&](const std::string& cmd) {
        if (std::this_thread::get_id() != original.load()) return false;
        if (is_variable_rate_command(cmd, kDecMotor) && is_zero_rate_command(cmd)) sent_stop = true;
        if (sent_stop && cmd == "e" && ++positions == 2) {
            // The second still position gets its timestamp. The verifier then stamps its verdict, after its
            // cancellation check and before the old cap can take the driver mutex to publish the result.
            stamps_to_verdict = 2;
        }
        return false;
    });
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, 10s));
    alpacacore::vendor::synscan::seams_for_testing(*driver).move_axis_cap_spawn.set([&](std::function<void()> body) {
        const bool old = original.load() == std::thread::id{};
        return std::thread([&, old, body = std::move(body)] {
            if (old) original = std::this_thread::get_id();
            body();
            if (old) old_done = true;
        });
    });
    observe.arm();
    driver->move_axis(1, 1.0);
    // Each step waits for the poll as well as the cap body, or a poll that runs late lets the link look stale.
    REQUIRE(advance_until(clock.inner, [&] { return at_verdict.load(); }, 500ms));
    driver->move_axis(1, 2.0);
    verdict.release();
    REQUIRE(wait_until([&] { return old_done.load(); }, 5s));
    CHECK(read_slewing(*driver) == SlewingRead::True);
    alpacacore::test::abort_slew_stepping(clock.inner, *driver);
    CHECK(read_slewing(*driver) == SlewingRead::False);
    driver->set_connected(false);
}

// The cap body's verification exchanges end at a disconnect: its status and position reads send nothing once the
// driver is closing, even when the body took its poll step before the slot cancelled it.
TEST_CASE("SynScan MoveAxis - a Disconnect during a cap stop sends none of its verification reads",
          "[synscan][telescope][goto-safety]") {
    ReplyStampClock clock;
    auto handset = make_handset(clock.inner);
    alpacacore::test::FakeMountServer server(handset->responder());
    REQUIRE(server.ok());
    alpacacore::test::Latch stamp;
    std::atomic<std::thread::id> cap{};
    std::atomic<bool> stamp_next{false};
    std::atomic<bool> held{false};
    std::atomic<bool> closing{false};
    std::atomic<int> late_reads{0};
    clock.on_stamp = [&] {
        if (cap.load() == std::this_thread::get_id() && stamp_next.exchange(false)) {
            held = true;
            stamp.block();
        }
    };
    SynScanSendFault observe(EHOSTUNREACH, [&](const std::string& cmd) {
        if (cap.load() != std::this_thread::get_id()) return false;
        if (is_variable_rate_command(cmd, kDecMotor) && is_zero_rate_command(cmd)) stamp_next = true;
        if (closing && (cmd == "L" || cmd == "e")) ++late_reads;
        return false;
    });
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, 10s));
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);
    alpacacore::vendor::synscan::seams_for_testing(*driver).move_axis_cap_spawn.set([&](std::function<void()> body) {
        return std::thread([&, body = std::move(body)] {
            cap = std::this_thread::get_id();
            body();
        });
    });
    alpacacore::vendor::synscan::seams_for_testing(*driver).closing.set([&] {
        closing = true;
        stamp.release();
        // The body takes its next poll step: step the clock so it reads while the driver is closing.
        if (clock.inner.wait_for_waiter_thread(cap.load(), 5s)) {
            clock.inner.advance(250ms);
            clock.inner.wait_for_woken_settled(5s);
        }
    });
    observe.arm();
    driver->move_axis(1, 1.0);
    const bool saw_stop = wait_until(
        [&] {
            if (held.load()) return true;
            if (clock.inner.wait_for_waiter_thread(cap.load(), 5ms)) clock.inner.advance(60s);
            return held.load();
        },
        10s);
    std::atomic<bool> disconnected{false};
    std::jthread disconnect([&] {
        driver->set_connected(false);
        disconnected = true;
    });
    const bool closed = clock.inner.drain_until([&] { return disconnected.load(); }, 250ms, 10s);
    disconnect.join();
    alpacacore::vendor::synscan::seams_for_testing(*driver).closing.set({});
    REQUIRE(saw_stop);
    CHECK(closed);
    CHECK(closing.load());
    CHECK(late_reads.load() == 0);
}

// A blocking SlewToCoordinates on its own thread over the fake clock (wait_for_slew_complete(), no slot context). What
// that thread sends and sleeps on is kept as one string: the first letter of each command, 'S' for a sleep.
// `before_send` (set before start()) runs on that thread ahead of each send, so a case can park the slew inside an
// exchange.
namespace {

struct BlockingSlewRig {
    alpacacore::test::FakeTaskClock clock;
    std::shared_ptr<FakeSynScanHandset> st = make_handset(clock);
    alpacacore::test::FakeMountServer server{st->responder()};
    std::unique_ptr<alpacacore::TelescopeDriver> driver;
    std::function<void(const std::string&)> before_send;
    std::atomic<std::thread::id> slewer_id{};
    std::atomic<bool> done{false};
    std::atomic<int> code{-1};  // the Alpaca error code the slew ended with, 0 when it returned
    std::string message;        // its text, once done
    std::mutex log_mutex;
    std::string log;
    std::thread slewer;
    SynScanSendFault observe{EHOSTUNREACH, [this](const std::string& cmd) {
                                 if (std::this_thread::get_id() != slewer_id.load()) return false;
                                 note(cmd.empty() ? '?' : cmd[0]);
                                 if (before_send) before_send(cmd);
                                 return false;
                             }};

    explicit BlockingSlewRig(bool v3 = false) {
        REQUIRE(server.ok());
        driver = v3 ? make_v3_driver(server.port(), clock) : make_driver(server.port(), clock);
        REQUIRE(alpacacore::test::settle_connected(*driver, true, 10s));
        alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);
        clock.set_before_sleep([this] {
            if (std::this_thread::get_id() == slewer_id.load()) note('S');
        });
        observe.arm();
    }
    ~BlockingSlewRig() {
        clock.set_before_sleep(nullptr);
        if (slewer.joinable()) {
            while (!done.load()) {  // a slew still parked on the clock: wake it until it ends
                clock.advance(std::chrono::hours(1));
                std::this_thread::sleep_for(5ms);
            }
            slewer.join();
        }
    }
    BlockingSlewRig(const BlockingSlewRig&) = delete;
    BlockingSlewRig& operator=(const BlockingSlewRig&) = delete;

    void note(char what) {
        std::lock_guard<std::mutex> guard(log_mutex);
        log += what;
    }
    std::string sent() {
        std::lock_guard<std::mutex> guard(log_mutex);
        return log;
    }
    void start(double ra, double dec) {
        slewer = std::thread([this, ra, dec] {
            slewer_id.store(std::this_thread::get_id());
            try {
                driver->slew_to_coordinates(ra, dec);
                code.store(0);
            } catch (const alpacacore::AlpacaException& ex) {
                message = ex.what();
                code.store(ex.error_code());
            } catch (...) {
                code.store(-1);
            }
            done.store(true);
        });
        REQUIRE(wait_until([&] { return slewer_id.load() != std::thread::id{}; }, 5s));
    }
    bool parked(std::chrono::milliseconds bound) { return clock.wait_for_waiter_thread(slewer_id.load(), bound); }
    // One step of the clock, taken once the slew is asleep on it.
    void step(std::chrono::milliseconds by = 200ms) {
        if (parked(1s)) {
            clock.advance(by);
            clock.wait_for_woken_settled(2s);
        }
    }
    // step_until() on the slew's thread; also ends when the slew returns.
    bool run_until(const std::function<bool()>& pred) {
        (void)alpacacore::test::step_until(
            clock, [&] { return pred() || done.load(); },
            {.step = 200ms, .limit = 10min, .rendezvous = 5s, .on_thread = slewer_id.load()});
        return pred();
    }
    bool run_until_done() {
        const bool finished = run_until([&] { return done.load(); });
        REQUIRE(finished);
        return finished;
    }
    // After each sleep of the landing the slew sends a command. In the settle time it only sleeps again ('S' in the
    // log), so the first 5 s step with no command is in it.
    void step_into_settle_time() {
        const auto commands = [this] {
            std::string log = sent();
            std::erase(log, 'S');
            return log;
        };
        std::string before;
        do {
            REQUIRE(parked(5s));
            before = commands();
            step(5s);
        } while (commands() != before && !done.load());
    }
};

int count_of(const std::string& log, char what) { return static_cast<int>(std::count(log.begin(), log.end(), what)); }

}  // namespace

// A newer motion command takes the claim while the slew sleeps between two status reads: its next wake ends it, with no
// further read.
TEST_CASE("SynScan SlewToCoordinates - a blocking slew overtaken while it sleeps sends no further status read",
          "[synscan][telescope][goto-safety]") {
    BlockingSlewRig rig;
    rig.start(5.5, 20.0);
    REQUIRE(rig.parked(5s));
    const std::string before = rig.sent();
    REQUIRE_NOTHROW(rig.driver->move_axis(1, 0.0));  // a Dec stop takes the claim
    rig.run_until_done();
    CHECK(rig.code.load() == alpacacore::AlpacaError::InvalidOperation);
    CHECK(rig.sent() == before);
}

// The status read that ends the start grace is held on the wire while a newer slew takes over: the old slew must not go
// on to read the position (the grace check) for a GOTO that is no longer its own.
TEST_CASE("SynScan SlewToCoordinates - a blocking slew overtaken during its start-grace status read reads no position",
          "[synscan][telescope][goto-safety]") {
    BlockingSlewRig rig;
    rig.st->no_motion.store(true);  // the GOTO is acknowledged and the handset never reports it in progress
    rig.st->land_on_goto.store(false);
    alpacacore::test::Latch held;
    std::atomic<bool> blocked{false};
    std::atomic<bool> goto_sent{false};
    std::atomic<Clock::rep> goto_at{0};
    rig.before_send = [&](const std::string& cmd) {
        if (cmd.front() == 'r') {
            goto_at = rig.clock.now().time_since_epoch().count();
            goto_sent = true;
        }
        const auto since = rig.clock.now().time_since_epoch().count() - goto_at.load();
        if (cmd == "L" && goto_sent.load() && since >= std::chrono::nanoseconds(2s).count() &&
            !blocked.exchange(true)) {
            held.block();
        }
    };
    rig.start(5.5, 20.0);
    REQUIRE(rig.run_until([&] { return blocked.load(); }));
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(2.5, 10.0));
    const std::string before = rig.sent();
    held.release();
    rig.run_until_done();
    CHECK(rig.code.load() == alpacacore::AlpacaError::InvalidOperation);
    CHECK(rig.sent() == before);
}

// The status poll swallows a failed read, so the check after it is what ends the slew on a link that dropped: at once,
// with no further sleep on the clock.
TEST_CASE("SynScan SlewToCoordinates - a blocking slew ends at once when its status read finds the link lost",
          "[synscan][telescope][goto-safety]") {
    BlockingSlewRig rig;
    rig.start(5.5, 20.0);
    REQUIRE(rig.parked(5s));
    REQUIRE(rig.server.drop_connections());
    rig.step(250ms);  // the wake reads the status over the dead link, and no step follows
    const bool ended = wait_until([&] { return rig.done.load(); }, 2s);
    CHECK(ended);
    rig.run_until_done();
    CHECK(rig.code.load() == alpacacore::AlpacaError::NotConnected);
}

// A Disconnect while the slew sleeps: the wake answers NotConnected, not the supersede error the lost claim would give.
TEST_CASE("SynScan SlewToCoordinates - a Disconnect while a blocking slew sleeps ends it as NotConnected",
          "[synscan][telescope][goto-safety]") {
    BlockingSlewRig rig;
    rig.start(5.5, 20.0);
    REQUIRE(rig.parked(5s));
    rig.driver->set_connected(false);
    rig.step(250ms);
    rig.run_until_done();
    CHECK(rig.code.load() == alpacacore::AlpacaError::NotConnected);
}

// A GOTO to where the mount already points is never reported in progress: the position is read once, at the end of the
// start grace, and not again on every poll of the rest of the hold.
TEST_CASE("SynScan SlewToCoordinates - a blocking slew to the current position reads the position once for its grace",
          "[synscan][telescope][goto-safety]") {
    BlockingSlewRig rig;
    rig.st->no_motion.store(true);
    rig.st->land_on_goto.store(false);
    rig.start(rig.driver->get_right_ascension(), rig.driver->get_declination());
    rig.run_until_done();
    CHECK(rig.code.load() == 0);
    CHECK(count_of(rig.sent(), 'e') <= 15);
}

// The default settle time is zero: no sleep follows the end of the slew.
TEST_CASE("SynScan SlewToCoordinates - a blocking slew with no settle time sleeps no more after its last status read",
          "[synscan][telescope][goto-safety]") {
    BlockingSlewRig rig;
    rig.start(5.5, 20.0);
    rig.run_until_done();
    REQUIRE(rig.code.load() == 0);
    const std::string log = rig.sent();
    CHECK(log.rfind('S') < log.rfind('L'));
}

// The settle sleep runs with the driver unlocked: a Disconnect during it ends the slew as NotConnected.
TEST_CASE("SynScan SlewToCoordinates - a Disconnect during the settle time ends a blocking slew as NotConnected",
          "[synscan][telescope][goto-safety]") {
    BlockingSlewRig rig;
    rig.driver->set_slew_settle_time(20);
    rig.start(5.5, 20.0);
    REQUIRE(rig.run_until([&] { return rig.sent().find('e') != std::string::npos; }));  // the slew end
    rig.step_into_settle_time();
    REQUIRE_FALSE(rig.done.load());
    rig.driver->set_connected(false);
    rig.step(20s);
    rig.run_until_done();
    CHECK(rig.code.load() == alpacacore::AlpacaError::NotConnected);
}

// A 16-bit mount's slew-end read is the only publish of the landing: the frame served afterwards is where the GOTO
// ended.
TEST_CASE("SynScan V3 - a blocking slew serves the position its slew-end read found",
          "[synscan][telescope][goto-safety]") {
    BlockingSlewRig rig(true);
    REQUIRE(rig.driver->get_right_ascension() != Catch::Approx(5.5).margin(0.01));
    rig.st->land_on_goto.store(false);
    rig.st->set_position("00003AAA,0E390000#");  // RA 5.5 h and Dec 20 deg in 16 bits: where the GOTO ends
    rig.start(5.5, 20.0);
    rig.run_until_done();
    INFO(rig.message);
    REQUIRE(rig.code.load() == 0);
    CHECK(rig.driver->get_right_ascension() == Catch::Approx(5.5).margin(0.01));
    CHECK(rig.driver->get_declination() == Catch::Approx(20.0).margin(0.01));
}

// A slew overtaken while its slew-end read is on the wire publishes nothing and clears nothing: the frame stays as it
// was, and the newer slew keeps Slewing while the handset reports its GOTO.
TEST_CASE("SynScan SlewToCoordinates - a blocking slew overtaken during its slew-end read leaves the newer slew alone",
          "[synscan][telescope][goto-safety]") {
    BlockingSlewRig rig;
    std::atomic<std::thread::id> body{};
    alpacacore::vendor::synscan::seams_for_testing(*rig.driver).slew_spawn.set([&](std::function<void()> fn) {
        return std::thread([&, fn = std::move(fn)] {
            body = std::this_thread::get_id();
            fn();
        });
    });
    alpacacore::test::Latch held;
    std::atomic<bool> goto_sent{false};
    std::atomic<bool> blocked{false};
    rig.before_send = [&](const std::string& cmd) {
        if (cmd.front() == 'r') goto_sent = true;
        if (cmd == "e" && goto_sent.load() && !blocked.exchange(true)) held.block();
    };
    const double ra_before = rig.driver->get_right_ascension();
    rig.start(5.5, 20.0);
    REQUIRE(rig.run_until([&] { return blocked.load(); }));
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(2.5, 10.0));
    rig.st->goto_never_ends.store(true);  // the newer GOTO runs on: its landing is the handset's (#3330)
    held.release();
    rig.run_until_done();
    CHECK(rig.code.load() == alpacacore::AlpacaError::InvalidOperation);
    CHECK(rig.driver->get_right_ascension() == Catch::Approx(ra_before));
    // The newer slew's GOTO is acknowledged at once and reported in progress, so Slewing stays true.
    const auto began = rig.clock.now();
    while (rig.clock.now() - began < 5s && rig.driver->get_slewing()) {
        if (rig.clock.wait_for_waiter_thread(body.load(), 200ms)) {
            rig.clock.advance(250ms);
            rig.clock.wait_for_woken_settled(2s);
        }
    }
    CHECK(rig.clock.now() - began >= 5s);
    CHECK(rig.driver->get_slewing());
}

// A slew body that the destructor cancels (the cancel ends its slot, not its motion claim) must not go on to read the
// position while the status read it was in is on the wire: it ends at the next ownership check.
TEST_CASE("SynScan destructor - a slew body cancelled during its start-grace status read reads no position",
          "[synscan][telescope][goto-safety][send-fault]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    st->no_motion.store(true);  // the GOTO is acknowledged and the handset never reports it in progress
    st->land_on_goto.store(false);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, 10s));
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);
    std::atomic<std::thread::id> body{};
    alpacacore::vendor::synscan::seams_for_testing(*driver).slew_spawn.set([&](std::function<void()> fn) {
        return std::thread([&, fn = std::move(fn)] {
            body = std::this_thread::get_id();
            fn();
        });
    });
    std::promise<void> release;
    const std::shared_future<void> gate = release.get_future().share();
    std::atomic<bool> goto_sent{false};
    std::atomic<bool> blocked{false};
    std::atomic<bool> released{false};
    std::atomic<Clock::rep> goto_at{0};
    std::atomic<int> position_reads_after{0};
    SynScanSendFault observe(EHOSTUNREACH, [&](const std::string& cmd) {
        if (std::this_thread::get_id() != body.load()) return false;
        if (cmd.front() == 'r') {
            goto_at = clock.now().time_since_epoch().count();
            goto_sent = true;
        }
        if (released.load() && cmd == "e") ++position_reads_after;
        const auto since = clock.now().time_since_epoch().count() - goto_at.load();
        if (cmd == "L" && goto_sent.load() && since >= std::chrono::nanoseconds(2s).count() &&
            !blocked.exchange(true)) {
            gate.wait_for(10s);
        }
        return false;
    });
    std::atomic<bool> closing{false};
    alpacacore::vendor::synscan::seams_for_testing(*driver).closing.set([&] {
        alpacacore::vendor::synscan::SynScanProtocolWrapper::link_holder_for_testing()->set_interrupt(
            false);  // the held read answers
        closing = true;
    });
    observe.arm();
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(5.5, 20.0));
    REQUIRE(wait_until(
        [&] {
            if (blocked.load()) return true;
            if (clock.wait_for_waiter_thread(body.load(), 10ms)) {
                clock.advance(200ms);
                clock.wait_for_woken_settled(2s);
            }
            return blocked.load();
        },
        30s));
    std::thread destroyer([&] { driver.reset(); });
    REQUIRE(wait_until([&] { return closing.load(); }, 5s));
    std::this_thread::sleep_for(300ms);  // the destructor has cancelled the body's slot and waits to join it
    released = true;
    release.set_value();
    destroyer.join();
    CHECK(position_reads_after.load() == 0);
}

// The settle time follows the last landing pass and is slept with the driver unlocked: a newer motion command that
// takes the mount during it ends the slew as superseded.
TEST_CASE("SynScan SlewToCoordinates - a blocking slew overtaken during its settle time ends as superseded",
          "[synscan][telescope][goto-safety]") {
    BlockingSlewRig rig;
    rig.driver->set_slew_settle_time(20);
    rig.start(5.5, 20.0);
    REQUIRE(rig.run_until([&] { return rig.sent().find('e') != std::string::npos; }));  // the slew end
    rig.step_into_settle_time();
    REQUIRE_FALSE(rig.done.load());
    CHECK(rig.driver->get_slewing());
    REQUIRE_NOTHROW(rig.driver->move_axis(1, 0.0));  // a Dec stop takes the claim
    CHECK_FALSE(rig.driver->get_slewing());          // the old claim no longer counts even before its settle sleep ends
    rig.step(20s);
    rig.run_until_done();
    CHECK(rig.code.load() == alpacacore::AlpacaError::InvalidOperation);
}

// The far miss names its distance: the arcseconds between the target and where the still mount reads.
TEST_CASE("SynScan V3 - a blocking GOTO that comes to rest far from its target reports the miss in arcsec",
          "[synscan][telescope][goto-safety]") {
    BlockingSlewRig rig(true);
    rig.st->land_on_goto.store(false);
    rig.start(5.5, 20.0);
    rig.run_until_done();
    REQUIRE(rig.code.load() == alpacacore::AlpacaError::DriverException);
    double reported = -1.0;
    REQUIRE(std::sscanf(rig.message.c_str(), "GOTO ended %lf arcsec from the target", &reported) == 1);
    const double expected = alpacacore::util::landing_miss_arcsec(
        {rig.driver->get_right_ascension(), rig.driver->get_declination()}, {5.5, 20.0});
    REQUIRE(expected > alpacacore::util::kLandingFarMissArcsec);
    CHECK(reported == Catch::Approx(expected).epsilon(0.01));
}

// #4147: the V3 landing is judged by its distance on the sky. 60 arcsec of it at Dec 89 is 3438 arcsec of RA angle. The
// same holds for a GOTO that never reads as running, which is good only when the mount already is at the target.
// Falsified by: util::landing_miss_arcsec() returning axis_movement_arcsec(), or synscan_telescope_driver.cpp
// at_target_locked() taking it instead (the case that never reads as running).
TEST_CASE("SynScan V3 - a GOTO that ends 60 arcsec off on the sky lands near the pole too (#4147)",
          "[synscan][telescope][goto-safety]") {
    const double dec = GENERATE(45.0, 89.0);
    const double miss_arcsec = GENERATE(60.0, 700.0);
    const bool never_running = GENERATE(false, true);
    CAPTURE(dec, miss_arcsec, never_running);
    BlockingSlewRig rig(true);
    rig.st->land_on_goto.store(false);
    rig.st->no_motion.store(never_running);
    const double ra = 5.5 + miss_arcsec / 3600.0 / 15.0 / std::cos(dec * std::numbers::pi / 180.0);
    char at[32];
    std::snprintf(at, sizeof(at), "0000%04X,%04X0000#", static_cast<unsigned>(std::lround(ra / 24.0 * 65536.0)),
                  static_cast<unsigned>(std::lround(dec / 360.0 * 65536.0)));
    rig.st->set_position(at);
    rig.start(5.5, dec);
    rig.run_until_done();
    CAPTURE(rig.message);
    if (miss_arcsec > alpacacore::util::kLandingFarMissArcsec) {
        CHECK(rig.code.load() == alpacacore::AlpacaError::DriverException);
    } else {
        CHECK(rig.code.load() == 0);
    }
}

// The landing gate's position reads end at once for a slew a newer slew took over, whatever they found.
TEST_CASE("SynScan V3 - a blocking slew overtaken during a landing read does not judge what it read",
          "[synscan][telescope][goto-safety]") {
    const int takeover_read = GENERATE(1, 3);  // the slew-end measurement or the landing gate's second read
    alpacacore::test::Latch held;
    std::atomic<int> reads{0};
    BlockingSlewRig rig(true);
    rig.st->land_on_goto.store(false);  // the mount stays far from the target, so a second still read is a far miss
    struct Release {
        alpacacore::test::Latch& latch;
        ~Release() { latch.release(); }
    } release{held};
    rig.before_send = [&](const std::string& cmd) {
        if (cmd == "E" && ++reads == takeover_read) held.block();
    };
    rig.start(5.5, 20.0);
    REQUIRE(rig.run_until([&] { return reads.load() >= takeover_read; }));
    REQUIRE(held.wait_entered());
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(2.5, 10.0));
    held.release();
    rig.run_until_done();
    CHECK(reads.load() == takeover_read);  // the old slew sends no further position reads
    CHECK(rig.code.load() == alpacacore::AlpacaError::InvalidOperation);
}

// A V3 landing that finds the link lost ends at once as NotConnected; the position read's own failure is swallowed.
TEST_CASE("SynScan V3 - a blocking slew ends at once when its landing read finds the link lost",
          "[synscan][telescope][goto-safety]") {
    BlockingSlewRig rig(true);
    rig.st->land_on_goto.store(false);
    rig.st->set_position("00003AAA,0E390000#");  // RA 5.5 h and Dec 20 deg in 16 bits: the GOTO ends on target
    rig.start(5.5, 20.0);
    REQUIRE(rig.run_until([&] { return count_of(rig.sent(), 'E') >= 2; }));
    REQUIRE(rig.parked(5s));  // asleep between two landing reads
    REQUIRE(rig.server.drop_connections());
    rig.step(250ms);  // the wake reads over the dead link, and no step follows
    const bool ended = wait_until([&] { return rig.done.load(); }, 2s);
    CHECK(ended);
    rig.run_until_done();
    CHECK(rig.code.load() == alpacacore::AlpacaError::NotConnected);
}

// #3709: the poll finds the link lost while the landing sleeps between two reads, so the slew meets the loss with no
// exchange of its own. The mount had not come to rest: the next Connect stops it.
TEST_CASE("SynScan V3 - a slew whose landing wait wakes on a lost link is stopped by the next Connect",
          "[synscan][telescope][link-lost][goto-safety]") {
    const bool blocking = GENERATE(true, false);
    CAPTURE(blocking);
    BlockingSlewRig rig(true);
    rig.st->drift_counts.store(4);  // about 79 arcsec per 16-bit read: the mount never holds still
    SlewBodyThread body;
    if (blocking) {
        rig.start(5.5, 20.0);
        REQUIRE(rig.run_until([&] { return rig.st->drift_reads.load() >= 3; }));
        REQUIRE(rig.parked(5s));
    } else {
        body.install(*rig.driver);
        rig.driver->slew_to_coordinates_async(5.5, 20.0);
        REQUIRE(body.step_until(rig.clock, [&] { return rig.st->drift_reads.load() >= 3; }));
        REQUIRE(rig.clock.wait_for_waiter_thread(body.id(), 5s));
    }
    rig.server.reset_connections();
    alpacacore::vendor::synscan::poll_status_now_for_testing(*rig.driver);
    REQUIRE_FALSE(rig.driver->get_connected());
    if (blocking) {
        rig.run_until_done();
        CHECK(rig.code.load() == alpacacore::AlpacaError::NotConnected);
    } else {
        REQUIRE(body.step_until(rig.clock, [&] { return body.finished(); }));
    }
    rig.st->drift_counts.store(0);
    const int stops = rig.st->command_count('M');
    alpacacore::test::call_stepping(rig.clock, [&] { rig.driver->set_connected(true); });
    REQUIRE(rig.driver->get_connected());
    CHECK(rig.st->command_count('M') == stops + 1);
    rig.driver->set_connected(false);
}

// A Disconnect while the landing waits between two reads: the wake answers NotConnected, not the supersede error.
TEST_CASE("SynScan V3 - a Disconnect during the landing wait ends a blocking slew as NotConnected",
          "[synscan][telescope][goto-safety]") {
    BlockingSlewRig rig(true);
    rig.st->land_on_goto.store(false);
    rig.st->set_position("00003AAA,0E390000#");
    rig.start(5.5, 20.0);
    REQUIRE(rig.run_until([&] { return count_of(rig.sent(), 'E') >= 2; }));
    REQUIRE(rig.parked(5s));
    rig.driver->set_connected(false);
    rig.step(250ms);
    rig.run_until_done();
    CHECK(rig.code.load() == alpacacore::AlpacaError::NotConnected);
}

// #3371: the same end of AbortSlew's stop check on its slew slot, which the disconnect has not cancelled yet: the check
// wakes while the driver closes and reads nothing more.
// Falsified by: synscan_telescope_driver.cpp verify_stop_locked() dropping `if (closing_.load())`, (the check goes on
// reading, and a disconnect waits on a slow handset's replies).
TEST_CASE("SynScan AbortSlew - a stop check that wakes while the driver closes reads nothing more",
          "[synscan][telescope][abort][goto-safety]") {
    namespace sc = alpacacore::vendor::synscan;
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    std::atomic<bool> closing{false};
    std::atomic<int> late_reads{0};
    auto driver = start_hanging_goto(*st, server, clock);
    sc::set_status_poll_paused_for_testing(*driver, true);
    const auto verify = abort_slew_named(*driver);
    REQUIRE(clock.wait_for_waiter_thread(verify, 5s));
    SynScanSendFault observe(EHOSTUNREACH, [&](const std::string& command) {
        if (closing && std::this_thread::get_id() == verify) ++late_reads;
        static_cast<void>(command);
        return false;
    });
    observe.arm();
    bool settled = false;
    sc::seams_for_testing(*driver).closing.set([&] {
        closing = true;
        clock.advance(250ms);
        settled = clock.wait_for_thread_settled(verify, 5s);
    });
    driver->set_connected(false);
    sc::seams_for_testing(*driver).closing.set({});
    CHECK(settled);
    CHECK(late_reads.load() == 0);
}

// #3371: a MoveAxis that lands during the read that would verify AbortSlew's stop takes the axes: the check ends there
// and publishes no stopped mount over the jog.
// Falsified by: synscan_telescope_driver.cpp verify_stop_locked() dropping `|| !owns() || slot_stopped(ctx)`, (Slewing
// reads false while the client's jog runs).
TEST_CASE("SynScan AbortSlew - a jog during a stop check's read ends the check and keeps Slewing true",
          "[synscan][telescope][abort][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    alpacacore::test::Latch read;
    // The check reads once per interval, and the read a still sample after the first one verifies the stop.
    constexpr int kVerifyingRead =
        static_cast<int>(alpacacore::util::kStillSampleSpacing / alpacacore::util::kStopVerifyPollInterval) + 1;
    std::atomic<int> reads{0};
    auto driver = start_hanging_goto(*st, server, clock);
    const alpacacore::test::ReleaseLatchOnExit release_read{read};
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);
    const auto verify = abort_slew_named(*driver);
    REQUIRE(clock.wait_for_waiter_thread(verify, 5s));
    {
        std::lock_guard<std::mutex> lock(st->before_reply_mutex);
        st->before_reply = [&](const std::string& command) {
            if (command == "L" && ++reads == kVerifyingRead) read.block();
        };
    }
    std::atomic<bool> queued{false};
    alpacacore::vendor::synscan::seams_for_testing(*driver).wire_turn_wait.set([&] { queued = true; });
    for (int i = 1; i < kVerifyingRead; ++i) {
        clock.advance(alpacacore::util::kStopVerifyPollInterval);
        REQUIRE(clock.wait_for_thread_settled(verify, 5s));
    }
    REQUIRE(reads == kVerifyingRead - 1);
    clock.advance(alpacacore::util::kStopVerifyPollInterval);
    REQUIRE(read.wait_entered());
    std::thread jog([&] { CHECK_NOTHROW(driver->move_axis(1, 1.0)); });  // its claim is taken before its send
    const bool claimed = wait_until([&] { return queued.load(); }, 5s);
    read.release();
    jog.join();
    alpacacore::vendor::synscan::seams_for_testing(*driver).wire_turn_wait.set({});
    REQUIRE(claimed);
    for (int i = 0; i < 20; ++i) {  // 5 s: past the check's rounds
        clock.advance(250ms);
        REQUIRE(clock.wait_for_woken_settled(5s));
    }
    CHECK(read_slewing(*driver) == SlewingRead::True);
    driver->move_axis(1, 0.0);
    driver->set_connected(false);
}

// #3371: the check of an AbortSlew that a new GOTO and a second AbortSlew overtook ends late: the second stop is still
// being verified, and only its own check ends that.
// Falsified by: synscan_telescope_driver.cpp ~EndVerify() dropping the comparison of `marker` with `claim`, (Slewing
// reads false before the second stop is verified).
TEST_CASE("SynScan AbortSlew - a stop check that ends late leaves the newer AbortSlew's check under way",
          "[synscan][telescope][abort][goto-safety]") {
    namespace sc = alpacacore::vendor::synscan;
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    alpacacore::test::Latch held;
    std::atomic<bool> late_check_ended{false};
    auto driver = start_hanging_goto(*st, server, clock);
    const alpacacore::test::ReleaseLatchOnExit release_held{held};
    sc::set_status_poll_paused_for_testing(*driver, true);
    // Tracking off: with a mode to restore, the held check keeps the wire turn and the new GOTO waits (#4196).
    REQUIRE_NOTHROW(driver->set_tracking(false));
    sc::seams_for_testing(*driver).slew_spawn.set([&](std::function<void()> body) {
        return std::thread([&, body = std::move(body)] {
            held.block();
            body();
            late_check_ended = true;
        });
    });
    REQUIRE_NOTHROW(driver->abort_slew());
    REQUIRE(held.wait_entered());
    REQUIRE_NOTHROW(driver->set_tracking(true));
    static_cast<void>(name_next_slew_body(*driver));  // the slew body's thread is not held
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(5.5, 20.0));
    REQUIRE(wait_until([&] { return st->goto_count.load() == 2; }, 5s));
    for (int second = 0; second < 9; ++second) {  // past the 8 s GOTO window
        REQUIRE(clock.wait_for_waiters(2, 5s));   // the paused poll and the slew body
        clock.advance(1s);
        REQUIRE(clock.wait_for_woken_settled(5s));
    }
    const auto verify = abort_slew_named(*driver);
    REQUIRE(clock.wait_for_waiter_thread(verify, 5s));
    held.release();
    REQUIRE(wait_until([&] { return late_check_ended.load(); }, 5s));
    sc::poll_status_now_for_testing(*driver);  // the frame: no GOTO in progress
    CHECK(read_slewing(*driver) == SlewingRead::True);
    REQUIRE(advance_body_until(clock, verify, [&] { return read_slewing(*driver) != SlewingRead::True; }));
    CHECK(read_slewing(*driver) == SlewingRead::False);
    driver->set_connected(false);
}

// #4408: the handset answers the stops of a MoveAxis time limit and RA turns on (`drift_counts`).
namespace {

struct IgnoredLimitRig : MoveAxisBoundRig {
    using SendFault = alpacacore::test::SendFaultGuard<alpacacore::vendor::synscan::SynScanProtocolWrapper>;

    IgnoredLimitRig() { driver->set_move_axis_time_limit(5s); }

    void turn_on() { st->drift_counts.store(2000); }  // about 155 arcsec per read
    void obey() { st->drift_counts.store(0); }
    void run_into_limit() {
        start_move(0);
        turn_on();
        require_error("the stop failed: ");
    }
    void require_error(const std::string& text) {
        std::string reason = "Slewing raised nothing";
        for (int n = 0; n < 60 && reason.find(text) == std::string::npos; ++n) {
            advance(250ms);
            (void)read_slewing(*driver, &reason);
        }
        INFO(reason);
        REQUIRE(reason.find(text) != std::string::npos);
    }
    // The stops ('M') that a Connect sends, once the mount obeys again. It checks an owed stop itself.
    int stops_of_next_connect() {
        obey();
        const int stops = st->command_count('M');
        alpacacore::test::call_stepping(clock, [&] { driver->set_connected(true); });
        REQUIRE(driver->get_connected());
        sc_bound::set_status_poll_paused_for_testing(*driver, true);
        return st->command_count('M') - stops;
    }
};

}  // namespace

TEST_CASE("SynScan MoveAxis - the next Connect sends the stop of a time limit that the mount ignored (#4408)",
          "[synscan][telescope][async][goto-safety][motion-limits][send-fault]") {
    enum class Then : std::uint8_t {
        DuringCheck,
        Nothing,
        LostRenewal,
        OtherAxisStopped,
        LostAbort,
        Park,
        // The rest end the MoveAxis. Until then a lost link owes its stop anyway (#2409).
        StopAgain,
        StopAgainNoTracking,
        RefusedCap,
        Goto,
        UnsentGoto
    };
    const auto then = GENERATE(Then::DuringCheck, Then::Nothing, Then::LostRenewal, Then::OtherAxisStopped,
                               Then::LostAbort, Then::Park, Then::StopAgain, Then::StopAgainNoTracking,
                               Then::RefusedCap, Then::Goto, Then::UnsentGoto);
    const bool link_lost = then >= Then::StopAgain && GENERATE(false, true);
    CAPTURE(then, link_lost);
    IgnoredLimitRig rig;
    auto& driver = *rig.driver;
    if (then == Then::DuringCheck) {
        rig.start_move(0);
        rig.turn_on();
        for (int n = 0; n < 40 && rig.stops(kRaMotor) == 0; ++n) rig.advance(250ms);
        REQUIRE(rig.stops(kRaMotor) == kStopCommands);
    } else {
        rig.run_into_limit();
    }
    if (then == Then::StopAgain) REQUIRE_NOTHROW(rig.call_parked([&] { driver.move_axis(0, 0.0); }));
    if (then == Then::StopAgainNoTracking) {  // the stop is out, and the handset refuses the tracking mode after it
        rig.st->reject_tracking.store(true);
        CHECK(alpacacore::test::error_code_of([&] { rig.call_parked([&] { driver.move_axis(0, 0.0); }); }) != 0);
        rig.st->reject_tracking.store(false);
    }
    if (then == Then::LostRenewal || then == Then::RefusedCap) {
        if (then == Then::RefusedCap) {
            sc_bound::seams_for_testing(driver).move_axis_cap_spawn.set(
                [](const std::function<void()>&) -> std::thread {
                    throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
                });
        }
        IgnoredLimitRig::SendFault fault(EHOSTUNREACH, [](const std::string& command) {
            return is_variable_rate_command(command, kRaMotor) && !is_zero_rate_command(command);
        });
        fault.arm();
        const int stops = rig.stops(kRaMotor);
        CHECK(alpacacore::test::error_code_of([&] { driver.move_axis(0, 0.5); }) != 0);
        CHECK(fault.failed() == 1);
        CHECK(rig.stops(kRaMotor) == stops + (then == Then::RefusedCap ? kStopCommands : 0));
    }
    if (then == Then::OtherAxisStopped) {  // by its own time limit, and that stop is verified
        rig.start_move(1);
        rig.require_error("MoveAxis on axis 1 ran 5 s, the longest allowed; the driver stopped it");
    }
    if (then == Then::LostAbort) {  // polls that read the mount still do not end what the lost stop owes
        IgnoredLimitRig::SendFault fault(EHOSTUNREACH, [](const std::string& command) { return command == "M"; });
        fault.arm();
        CHECK(alpacacore::test::error_code_of([&] { rig.call_parked([&] { driver.abort_slew(); }); }) != 0);
        fault.disarm();
        rig.obey();
        REQUIRE_NOTHROW(rig.call_parked([&] { driver.move_axis(0, 0.0); }));
        rig.advance(12s);
    }
    if (then == Then::Goto) {  // the handset takes the stop in front of it, and does not answer the GOTO
        rig.st->reject_goto.store(true);
        REQUIRE_NOTHROW(driver.slew_to_coordinates_async(5.5, 20.0));
        REQUIRE(wait_until([&] { return read_slewing(driver) == SlewingRead::Threw; }, 10s));
        rig.st->reject_goto.store(false);
    }
    if (then == Then::UnsentGoto) {
        IgnoredLimitRig::SendFault fault(EHOSTUNREACH,
                                         [](const std::string& command) { return command.rfind('r', 0) == 0; });
        fault.arm();
        REQUIRE_NOTHROW(driver.slew_to_coordinates_async(5.5, 20.0));
        REQUIRE(wait_until([&] { return read_slewing(driver) == SlewingRead::Threw; }, 10s));
        CHECK(fault.failed() == 1);
    }
    if (then == Then::Park) {  // it fails as that GOTO does, and the mount ignores the three stops after it too
        rig.st->reject_goto.store(true);
        auto body = name_next_slew_body(driver);
        REQUIRE_NOTHROW(driver.park());
        REQUIRE(body.wait_for(5s) == std::future_status::ready);
        REQUIRE(advance_body_until(rig.clock, body.get(), [&] { return read_slewing(driver) == SlewingRead::Threw; }));
        rig.st->reject_goto.store(false);
    }
    if (link_lost) {
        rig.server.reset_connections();
        sc_bound::poll_status_now_for_testing(driver);
        REQUIRE_FALSE(driver.get_connected());
    } else {
        driver.set_connected(false);
    }
    CHECK(rig.stops_of_next_connect() == 1);
    CHECK(driver.get_tracking());
    driver.set_connected(false);
    CHECK(rig.stops_of_next_connect() == 0);
}

// #4408: a stop owed to a mount at rest, or to a motion that is over, would end what another client started since.
TEST_CASE("SynScan MoveAxis - the next Connect owes no stop once a time limit's stop is done with (#4408)",
          "[synscan][telescope][async][goto-safety][motion-limits][send-fault]") {
    enum class Then : std::uint8_t {
        Verified,
        StopObeyed,
        Renewed,
        LostGoto,
        Goto,
        Park,
        Aborted,
        PulseTracking,
        NoLimit
    };
    const auto then = GENERATE(Then::Verified, Then::StopObeyed, Then::Renewed, Then::LostGoto, Then::Goto, Then::Park,
                               Then::Aborted, Then::PulseTracking, Then::NoLimit);
    CAPTURE(then);
    IgnoredLimitRig rig;
    auto& driver = *rig.driver;
    if (then == Then::Verified) {
        rig.start_move(0);
        rig.require_error("the driver stopped it");
    } else if (then == Then::NoLimit) {  // MoveAxis(axis, 0) has no check: its answer is the stop
        rig.start_move(0);
        rig.turn_on();
        REQUIRE_NOTHROW(rig.call_parked([&] { driver.move_axis(0, 0.0); }));
    } else if (then == Then::PulseTracking) {  // the time limit of a guide pulse whose stop failed (#3921)
        const int spawned = rig.bound_spawns.load();
        rig.st->reject_tracking.store(true);
        start_ra_pulse_parked(rig.clock, driver);
        for (int n = 0; n < 40 && rig.bound_spawns.load() == spawned; ++n) rig.advance(250ms);
        REQUIRE(rig.bound_spawns.load() == spawned + 1);
        REQUIRE(rig.clock.wait_for_waiter_thread(rig.bound_thread.load(), 20s));
        rig.st->reject_tracking.store(false);
        rig.turn_on();
        rig.require_error("the stop failed: ");
        rig.obey();
        REQUIRE_NOTHROW(driver.set_tracking(true));  // ends the move (#4328)
    } else {
        // With Tracking off only the answer to the GOTO says that the handset took the stop in front of it.
        if (then == Then::Park) REQUIRE_NOTHROW(driver.set_tracking(false));
        rig.run_into_limit();
        rig.obey();
    }
    if (then == Then::StopObeyed) {
        REQUIRE_NOTHROW(rig.call_parked([&] { driver.move_axis(0, 0.0); }));
        rig.advance(12s);  // the polls see the mount at rest
    }
    if (then == Then::LostGoto) {  // the same after the stop in front of a GOTO that gets no answer
        rig.st->reject_goto.store(true);
        REQUIRE_NOTHROW(driver.slew_to_coordinates_async(5.5, 20.0));
        REQUIRE(wait_until([&] { return read_slewing(driver) == SlewingRead::Threw; }, 10s));
        rig.advance(12s);
    }
    if (then == Then::Renewed) {
        rig.start_move(0);
        REQUIRE_NOTHROW(rig.call_parked([&] { driver.move_axis(0, 0.0); }));
    }
    if (then == Then::Goto || then == Then::Park) {  // parked on the clock: its body has the handset's answer
        rig.st->goto_never_ends.store(true);
        auto body = name_next_slew_body(driver);
        REQUIRE_NOTHROW(then == Then::Park ? driver.park() : driver.slew_to_coordinates_async(5.5, 20.0));
        REQUIRE(body.wait_for(5s) == std::future_status::ready);
        REQUIRE(rig.clock.wait_for_waiter_thread(body.get(), 20s));
        REQUIRE(rig.st->goto_count.load() == 1);
    }
    if (then == Then::Aborted) {
        const auto verify = abort_slew_named(driver);
        REQUIRE(advance_body_until(rig.clock, verify, [&] { return read_slewing(driver) == SlewingRead::False; }));
    }
    driver.set_connected(false);
    CHECK(rig.stops_of_next_connect() == 0);
}
