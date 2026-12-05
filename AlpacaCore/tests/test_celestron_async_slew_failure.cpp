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

#ifndef _WIN32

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
#include <optional>
#include <string>
#include <system_error>
#include <thread>
#include <tuple>
#include <utility>
#include <vector>

#include "catch2_compat.h"
#include "celestron_landing_model.h"
#include "concurrency_stress.h"  // settle_connected
#include "driver_rig.h"
#include "fake_mount_server.h"
#include "fake_task_clock.h"

namespace {

using Clock = std::chrono::steady_clock;

// The fake mount reports pier W at longitude 0. Choose an hour angle of +1 h
// so the target stays on that pier side regardless of the wall clock.
double no_flip_ra_hours() {
    const double days =
        std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count() / 86400.0;
    const double d = 2440587.5 + days - 2451545.0;
    const double lst_hours = std::fmod(std::fmod(280.46061837 + 360.98564736629 * d, 360.0) + 360.0, 360.0) / 15.0;
    return std::fmod(lst_hours - 1.0 + 24.0, 24.0);
}

struct FakeCelestronState {
    // The GOTO timer reads this clock. A case that steps the driver on a
    // FakeTaskClock points it there, so the slew runs in virtual time too.
    alpacacore::util::TaskClock* clock = &alpacacore::util::default_task_clock();
    alpacacore::util::TaskClock::clock::time_point now() const { return clock->now(); }
    std::atomic<bool> reject_goto{false};     // true: swallow the GOTO -> the wrapper times out and throws
    std::atomic<bool> goto_cancelled{false};  // set by the cancel-goto command, cleared by the next GOTO
    std::atomic<bool> hold_slew{false};
    std::atomic<bool> shifted_position{false};
    std::atomic<bool> reject_next_position_reply{false};
    std::atomic<bool> reject_position_after_slew{false};
    std::atomic<bool> reject_next_tracking_write{false};
    std::atomic<bool> malformed_next_slew_status{false};
    std::atomic<int> malformed_slew_status{0};
    std::atomic<bool> invalid_next_mc_slew_status{false};
    std::atomic<bool> invalid_mc_slew_status{false};
    std::atomic<int> slew_status_polls{0};
    std::atomic<int> mc_slew_status_polls{0};
    std::atomic<bool> invalid_next_home_status{false};
    std::atomic<bool> mute{false};
    std::atomic<bool> tracking_on{true};  // what the 't' query answers: EQ-North when on, Off when not
    std::atomic<int> requests{0};
    std::atomic<int> muted_ra_stops{0};  // rate-0 variable-rate moves on the RA motor (0x10) that arrived while muted
    std::atomic<char> pier_side{'W'};
    std::atomic<unsigned char> model_id{24};  // CGX-L
    std::atomic<unsigned char> firmware_major{5};
    std::atomic<unsigned char> firmware_minor{35};
    std::atomic<int> goto_count{0};
    std::atomic<int> cancel_goto_count{0};
    std::atomic<Clock::rep> goto_started{0};
    // #2409 landing model: a GOTO the fake accepts on the hand-controller path ('r'/'R') moves the reported position
    // to its target, unless miss_landing keeps the old one (a GOTO that comes to rest far from its target).
    std::atomic<bool> miss_landing{false};
    std::atomic<bool> odd_goto_reply{false};    // answer a GOTO with "1#" instead of "#", and start nothing
    std::atomic<int> ignore_cancels{0};         // this many cancel-goto commands are answered but do not stop the GOTO
    std::atomic<int> first_cancel_delay_ms{0};  // the next cancel-goto is answered this late (then 0 again)
    std::atomic<bool> unsettled{false};         // every position read is 40 arcsec further in RA: never still
    std::atomic<int> drift_reads{0};
    std::atomic<bool> reject_positions{false};  // every position read goes unanswered
    std::atomic<bool> aligned{true};            // what the hand controller's alignment query ('J') answers
    std::atomic<int> alignment_byte{-1};        // >= 0: 'J' answers this byte instead; -2: 'J' goes unanswered
    std::atomic<bool> hold_home{false};         // MC_LEVEL_DONE answers "not done" while set
    std::atomic<int> goto_count_at_write{-1};   // goto_count when the last site ('W') or time ('H') write arrived
    alpacacore::test::CelestronLanding landing;
    void land(const std::string& chunk) { landing.land(chunk, miss_landing.load()); }
    std::string position() const { return landing.position(); }
    std::mutex command_mutex;
    std::vector<std::string> commands;
    void record(const std::string& command) {
        std::lock_guard<std::mutex> lock(command_mutex);
        commands.push_back(command);
    }
    int command_count(char prefix) {
        std::lock_guard<std::mutex> lock(command_mutex);
        return static_cast<int>(std::count_if(commands.begin(), commands.end(), [prefix](const std::string& command) {
            return !command.empty() && command[0] == prefix;
        }));
    }
    int guide_command_count(int axis) {
        const auto device = static_cast<unsigned char>(axis == 0 ? 0x10 : 0x11);
        std::lock_guard<std::mutex> lock(command_mutex);
        return static_cast<int>(std::count_if(commands.begin(), commands.end(), [device](const std::string& command) {
            return command.size() >= 8 && command[0] == 'P' && static_cast<unsigned char>(command[2]) == device &&
                   static_cast<unsigned char>(command[3]) == 0x26;
        }));
    }
    static constexpr auto kGotoDuration = std::chrono::milliseconds(1500);
    bool goto_in_progress() const {
        if (goto_count.load() == 0 || goto_cancelled.load()) return false;
        if (hold_slew.load()) return true;
        const auto started = Clock::time_point(Clock::duration(goto_started.load()));
        return now() - started < kGotoDuration;
    }
    std::string goto_reply(const std::string& chunk) {
        if (reject_goto.load()) {
            return "";  // no reply at all: the response timeout fires inside the slew task
        }
        if (odd_goto_reply.load()) {
            return "1#";
        }
        land(chunk);
        goto_cancelled.store(false);
        goto_started.store(now().time_since_epoch().count());
        goto_count.fetch_add(1);
        return "#";
    }
};

alpacacore::test::FakeMountServer::Responder celestron_responder(const std::shared_ptr<FakeCelestronState>& st) {
    return [st](const std::string& chunk) -> std::string {
        st->requests.fetch_add(1);
        if (st->mute.load()) {
            // MoveAxis(0, 0)'s stop: the variable-rate move (0x06) at rate 0 on the RA motor.
            if (chunk.size() >= 6 && chunk[0] == 'P' && static_cast<unsigned char>(chunk[2]) == 0x10 &&
                static_cast<unsigned char>(chunk[3]) == 0x06 && chunk[4] == 0 && chunk[5] == 0) {
                st->muted_ra_stops.fetch_add(1);
            }
            return "";
        }
        if (chunk.empty()) return "0#";
        if (chunk[0] == 'T' || chunk[0] == 'P' || chunk[0] == 'M' || chunk[0] == 'W' || chunk[0] == 'H' ||
            chunk[0] == 's' || chunk[0] == 'S') {
            st->record(chunk);
        }
        if (chunk[0] == 'W' || chunk[0] == 'H') st->goto_count_at_write.store(st->goto_count.load());
        switch (chunk[0]) {
            case 'm':
                return std::string(1, static_cast<char>(st->model_id.load())) + "#";
            case 'V':
                return std::string(1, static_cast<char>(st->firmware_major.load())) +
                       static_cast<char>(st->firmware_minor.load()) + "#";
            case 'w':
                return std::string(8, '\0') + "#";
            case 'W':
                return "#";
            case 'e':
            case 'E':
            case 'z':
            case 'Z':
                if (st->reject_next_position_reply.exchange(false) || st->reject_positions.load()) return "";
                if (st->unsettled.load()) {
                    std::array<char, 32> text{};
                    std::snprintf(text.data(), text.size(), "%06X00,20000500#",
                                  static_cast<unsigned>(0x12AB05 + 0x200 * st->drift_reads.fetch_add(1)) & 0xFFFFFFu);
                    return text.data();
                }
                return st->shifted_position.load() ? "13AB0500,21000500#" : st->position() + "#";
            case 'r':
            case 'R':
            case 'b':
            case 'B':
                return st->goto_reply(chunk);
            case 'L':
                st->slew_status_polls.fetch_add(1);
                if (st->malformed_next_slew_status.exchange(false)) return "01#";
                if (const int malformed = st->malformed_slew_status.load(); malformed == 1) return "01#";
                if (st->malformed_slew_status.load() == 2) return "0junk#";
                if (st->goto_count.load() > 0 && !st->goto_in_progress() &&
                    st->reject_position_after_slew.exchange(false)) {
                    st->reject_next_position_reply.store(true);
                    return "0#";
                }
                return st->goto_in_progress() ? "1#" : "0#";
            case 'M':  // cancel goto
                st->cancel_goto_count.fetch_add(1);
                if (const int delay = st->first_cancel_delay_ms.exchange(0); delay > 0) {
                    std::this_thread::sleep_for(std::chrono::milliseconds(delay));
                }
                if (st->ignore_cancels.load() > 0) {
                    st->ignore_cancels.fetch_sub(1);
                    return "#";
                }
                st->goto_cancelled.store(true);
                return "#";
            case 'J': {  // alignment complete (the slew-safety gate requires it)
                const int byte = st->alignment_byte.load();
                if (byte == -2) return "";
                if (byte >= 0) return std::string(1, static_cast<char>(byte)) + "#";
                return st->aligned.load() ? "1#" : "0#";
            }
            case 'p':  // pier side used by the DEC guide command
                return std::string{st->pier_side.load(), '#'};
            case 't':  // tracking mode query
                return st->tracking_on.load() ? std::string("\x02#") : std::string("\x00#", 2);
            case 'T':
                if (st->reject_next_tracking_write.exchange(false)) return "";
                return "#";
            case 'P': {  // AUX passthrough: P len dev op ...
                const unsigned char op = chunk.size() > 3 ? static_cast<unsigned char>(chunk[3]) : 0;
                const unsigned char device = chunk.size() > 2 ? static_cast<unsigned char>(chunk[2]) : 0;
                if (op == 0xFE && device == 0x32) {  // DEC autoguider port firmware probe
                    return std::string("\x01\x00#", 3);
                }
                if (op == 0xFE) {  // complete the binary firmware reply for absent bus devices
                    return std::string("\x00\x00#", 3);
                }
                if (op == 0x26) {  // MC_AUX_GUIDE
                    return "#";
                }
                if (op == 0x02 || op == 0x17) {  // MC_GOTO_FAST / MC_GOTO_SLOW
                    return st->goto_reply(chunk);
                }
                if (op == 0x12) {  // MC_LEVEL_DONE
                    return st->hold_home.load() ? std::string("\x00#", 2) : std::string("\xFF#");
                }
                if (op == 0x13) {  // MC_SLEW_DONE
                    st->mc_slew_status_polls.fetch_add(1);
                    if (st->invalid_next_mc_slew_status.exchange(false)) return std::string("\x01#", 2);
                    if (st->invalid_mc_slew_status.load()) return std::string("\x01#", 2);
                    return st->goto_in_progress() ? std::string("\x00#", 2) : std::string("\xFF#");
                }
                return std::string("\xFF#");
            }
            default:
                return "0#";
        }
    };
}

alpacacore::vendor::celestron::ConnectionInfo endpoint(int port, int timeout_ms = 1000) {
    alpacacore::vendor::celestron::ConnectionInfo info;
    info.type = alpacacore::vendor::celestron::ConnectionType::Network;
    info.host = "127.0.0.1";
    info.tcp_port = port;
    info.response_timeout_ms = timeout_ms;
    return info;
}

std::unique_ptr<alpacacore::TelescopeDriver> make_driver(int port, alpacacore::util::TaskClock& clock) {
    return alpacacore::vendor::celestron::create_celestron_telescope_with_site(
        0, endpoint(port), std::nullopt, std::nullopt, std::nullopt, std::nullopt,
        alpacacore::vendor::celestron::CelestronAlignmentSetting::Auto, clock);
}

bool wait_until(const std::function<bool()>& pred, int timeout_ms) {
    const auto deadline = Clock::now() + std::chrono::milliseconds(timeout_ms);
    while (Clock::now() < deadline) {
        if (pred()) return true;
        // Real time: the fake mount and the test's own polling run on the host clock, not the driver's task clock.
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    return pred();
}

// Steps the fake clock one `step` at a time, once a driver task is parked on
// it, until `pred` holds or `real_limit` of real time passes. The bound is real
// time, not a step count: another thread's waiter satisfies the rendezvous
// while the task under test is still on the socket, so a step budget can run
// out in milliseconds. Each step waits for the woken task to settle, so no
// step lands between two of its waits.
bool advance_until(alpacacore::test::FakeTaskClock& clock, const std::function<bool()>& pred,
                   std::chrono::milliseconds step = std::chrono::milliseconds(250),
                   std::chrono::seconds real_limit = std::chrono::seconds(60)) {
    const auto deadline = Clock::now() + real_limit;
    while (Clock::now() < deadline) {
        if (pred()) return true;
        clock.wait_for_waiters(1, std::chrono::milliseconds(100));
        clock.advance(step);
        clock.wait_for_woken_settled(std::chrono::seconds(2));
    }
    return pred();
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
    const bool began = wait_until([&] { return started() || done.load(); }, 5000);
    const bool finished = began && advance_until(clock, [&] { return done.load(); });
    while (!done.load()) {
        clock.advance(std::chrono::hours(1));  // release a hung caller (it may park again) so the thread can join
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    caller.join();
    REQUIRE(began);
    REQUIRE(finished);
    if (error) std::rethrow_exception(error);
}

// Threw only for the driver-specific DriverException (0x500) the #575 contract
// requires; any other code is ThrewOther, so a changed code fails the tests.
enum class SlewingRead : std::uint8_t { True, False, Threw, ThrewOther };

void keep_current_park_on_same_pier(FakeCelestronState& st, alpacacore::TelescopeDriver& driver) {
    const int side = driver.get_destination_side_of_pier(driver.get_right_ascension(), driver.get_declination());
    REQUIRE((side == 0 || side == 1));
    st.pier_side = side == 0 ? 'W' : 'E';
}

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
    auto st = std::make_shared<FakeCelestronState>();
    st->tracking_on.store(false);
    alpacacore::test::FakeMountServer server(celestron_responder(st));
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
    CHECK_FALSE(wait_until([&] { return st->goto_count.load() != 0; }, 300));
    CHECK(st->cancel_goto_count.load() == 0);
    CHECK_FALSE(driver->get_slewing());

    // With Tracking on (re-read on the next connect) the same call goes through.
    driver->set_connected(false);
    st->tracking_on.store(true);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    REQUIRE(driver->get_tracking());
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(ra, 20.0));
    CHECK(wait_until([&] { return st->goto_count.load() != 0; }, 3000));
    driver->set_connected(false);
}

TEST_CASE("Celestron async - a GOTO the hand controller never acknowledges surfaces through Slewing (#575)",
          "[celestron][telescope][async][slewfailure]") {
    auto st = std::make_shared<FakeCelestronState>();
    alpacacore::test::FakeMountServer server(celestron_responder(st));
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::celestron::create_celestron_telescope(0, endpoint(server.port()));
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));

    st->reject_goto.store(true);
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(no_flip_ra_hours(), 20.0));
    // True: published before the task ran. Threw: the task won mutex_ first
    // and its dispatch already failed -- never a silent False.
    const SlewingRead first = read_slewing(*driver);
    REQUIRE((first == SlewingRead::True || first == SlewingRead::Threw));

    std::string message;
    REQUIRE(wait_until([&] { return read_slewing(*driver, &message) == SlewingRead::Threw; }, 10000));
    CHECK_FALSE(message.empty());
    CHECK(message.find("Slew") != std::string::npos);
    CHECK(read_slewing(*driver) == SlewingRead::Threw);  // preserved, not one-shot
    CHECK_FALSE(driver->get_at_home());                  // a GOTO failure does not compromise the home flag

    // A retried initiator against a responsive controller clears it.
    st->reject_goto.store(false);
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(no_flip_ra_hours(), 20.0));
    CHECK(read_slewing(*driver) == SlewingRead::True);
    REQUIRE(wait_until([&] { return st->goto_count.load() > 0; }, 5000));
    REQUIRE(wait_until([&] { return read_slewing(*driver) == SlewingRead::False; }, 15000));
    CHECK(st->goto_count.load() == 1);  // the retried slew sends exactly one GOTO
    driver->set_connected(false);
}

TEST_CASE("Celestron MoveAxis - failed dispatch preserves a stored slew error",
          "[celestron][telescope][async][slewfailure]") {
    auto st = std::make_shared<FakeCelestronState>();
    alpacacore::test::FakeMountServer server(celestron_responder(st));
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::celestron::create_celestron_telescope(0, endpoint(server.port()));
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));

    st->reject_goto.store(true);
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(no_flip_ra_hours(), 20.0));
    REQUIRE(wait_until([&] { return read_slewing(*driver) == SlewingRead::Threw; }, 10000));

    st->reject_goto.store(false);
    REQUIRE(server.drop_connections());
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
    auto st = std::make_shared<FakeCelestronState>();
    alpacacore::test::FakeMountServer server(celestron_responder(st));
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::celestron::create_celestron_telescope(0, endpoint(server.port()));
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));

    st->reject_goto.store(true);
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(no_flip_ra_hours(), 20.0));
    REQUIRE(wait_until([&] { return read_slewing(*driver) == SlewingRead::Threw; }, 10000));

    st->reject_goto.store(false);
    REQUIRE_NOTHROW(driver->move_axis(0, 0.5));
    CHECK(driver->get_slewing());
    REQUIRE_NOTHROW(driver->move_axis(0, 0.0));
    CHECK_FALSE(driver->get_slewing());
    driver->set_connected(false);
}

// #2431: a MoveAxis supersedes a slew body without joining it. While that body still runs, its published
// slewing_cached_ (false) must not hide the axis the MoveAxis set moving. The body is held right after its GOTO
// exchange, before it publishes anything, so the order of the two checks in get_slewing() decides the read.
TEST_CASE("Celestron MoveAxis - Slewing reads the moving axis while a superseded slew body still runs",
          "[celestron][telescope][async][slewfailure]") {
    auto st = std::make_shared<FakeCelestronState>();
    alpacacore::test::FakeMountServer server(celestron_responder(st));
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::celestron::create_celestron_telescope(0, endpoint(server.port()));
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));

    std::atomic<bool> held{false};
    std::promise<void> release;
    std::shared_future<void> released = release.get_future().share();
    alpacacore::vendor::celestron::set_slew_body_hook_for_testing(
        *driver, [&held, released](const alpacacore::vendor::celestron::SlewBodyStopReason&) {
            held.store(true);
            (void)released.wait_for(std::chrono::seconds(5));  // bounded, so a regression fails instead of hanging
        });
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(no_flip_ra_hours(), 20.0));
    REQUIRE(wait_until([&] { return held.load(); }, 5000));

    REQUIRE_NOTHROW(driver->move_axis(0, 0.5));  // supersedes the held body without joining it
    CHECK(driver->get_slewing());                // the moving axis, not the body's published false
    release.set_value();
    REQUIRE_NOTHROW(driver->move_axis(0, 0.0));
    alpacacore::vendor::celestron::set_slew_body_hook_for_testing(*driver, nullptr);
    driver->set_connected(false);
}

TEST_CASE("Celestron Unpark - a no-op Unpark clears a stored slew error",
          "[celestron][telescope][async][slewfailure]") {
    auto st = std::make_shared<FakeCelestronState>();
    alpacacore::test::FakeMountServer server(celestron_responder(st));
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::celestron::create_celestron_telescope(0, endpoint(server.port()));
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));

    st->reject_goto.store(true);
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(no_flip_ra_hours(), 20.0));
    REQUIRE(wait_until([&] { return read_slewing(*driver) == SlewingRead::Threw; }, 10000));

    // An Unpark with no park in flight claims nothing and joins nothing (decision 0006): the failing body finishes its
    // own failure, so Slewing reads false once its stop is answered, not necessarily when Unpark returns.
    REQUIRE_NOTHROW(driver->unpark());
    CHECK(wait_until([&] { return read_slewing(*driver) == SlewingRead::False; }, 5000));
    driver->set_connected(false);
}

TEST_CASE("Celestron async - HC completion-poll failure persists through Slewing",
          "[celestron][telescope][async][slewfailure]") {
    auto st = std::make_shared<FakeCelestronState>();
    alpacacore::test::FakeMountServer server(celestron_responder(st));
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::celestron::create_celestron_telescope(0, endpoint(server.port()));
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));

    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(no_flip_ra_hours(), 20.0));
    REQUIRE(wait_until([&] { return st->goto_count.load() > 0; }, 5000));
    st->mute.store(true);  // The hand controller stops answering its "L" status query.

    std::string message;
    // The poll's link fault may be latched before the slew body stores its own error: wait for the stored one.
    REQUIRE(wait_until(
        [&] {
            return read_slewing(*driver, &message) == SlewingRead::Threw &&
                   message.find("Slew completion polling failed") != std::string::npos;
        },
        10000));
    CHECK(read_slewing(*driver) == SlewingRead::Threw);
    driver->set_connected(false);
}

TEST_CASE("Celestron Slewing - a direct hardware status-poll failure is propagated",
          "[celestron][telescope][async][slewfailure]") {
    auto st = std::make_shared<FakeCelestronState>();
    alpacacore::test::FakeMountServer server(celestron_responder(st));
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
        CHECK(std::string(ex.what()).find("invalid response") != std::string::npos);
    }
    CHECK(st->slew_status_polls.load() - polls_before == 3);
    CHECK(st->cancel_goto_count.load() == 0);  // an idle status GET does not stop a mount
    driver->set_connected(false);
}

TEST_CASE("Celestron async - one bad HC or MC status poll recovers before the failure threshold",
          "[celestron][telescope][async][slewfailure]") {
    for (const bool motor_controller : {false, true}) {
        alpacacore::test::FakeTaskClock clock;
        auto st = std::make_shared<FakeCelestronState>();
        st->clock = &clock;
        st->hold_slew.store(true);
        if (motor_controller) {
            st->firmware_major.store(0);
            st->firmware_minor.store(0);
            st->invalid_next_mc_slew_status.store(true);
        } else {
            st->malformed_next_slew_status.store(true);
        }
        alpacacore::test::FakeMountServer server(celestron_responder(st));
        REQUIRE(server.ok());
        auto driver = make_driver(server.port(), clock);
        REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
        // The status poll's own L reads would add to the count this case pins: pause its ticks.
        alpacacore::vendor::celestron::set_status_poll_paused_for_testing(*driver, true);

        REQUIRE_NOTHROW(driver->slew_to_coordinates_async(no_flip_ra_hours(), 20.0));
        REQUIRE(wait_until([&] { return st->goto_count.load() > 0; }, 5000));
        const auto poll_count = [&] {
            return motor_controller ? st->mc_slew_status_polls.load() : st->slew_status_polls.load();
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
    alpacacore::test::FakeTaskClock clock;
    auto st = std::make_shared<FakeCelestronState>();
    st->clock = &clock;
    st->hold_slew.store(true);
    alpacacore::test::FakeMountServer server(celestron_responder(st));
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    // The status poll's own L reads would add to the count this case pins: pause its ticks. It still parks on the
    // clock, so the slew's completion loop is the second waiter.
    alpacacore::vendor::celestron::set_status_poll_paused_for_testing(*driver, true);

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
    const bool goto_dispatched = wait_until([&] { return st->goto_count.load() > 0; }, 5000);
    const bool waiting_for_poll = clock.wait_for_waiters(2, std::chrono::seconds(2));
    const int polls_before = st->slew_status_polls.load();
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
    driver->set_connected(false);
}

TEST_CASE("Celestron sync slew - tracking restoration failure is propagated",
          "[celestron][telescope][async][slewfailure]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = std::make_shared<FakeCelestronState>();
    st->clock = &clock;
    alpacacore::test::FakeMountServer server(celestron_responder(st));
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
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
    const bool goto_dispatched = wait_until([&] { return st->goto_count.load() > 0; }, 5000);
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
    auto st = std::make_shared<FakeCelestronState>();
    st->firmware_major.store(0);
    st->firmware_minor.store(0);  // no usable HC: use MC_GOTO_FAST and MC_SLEW_DONE
    alpacacore::test::FakeMountServer server(celestron_responder(st));
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::celestron::create_celestron_telescope(0, endpoint(server.port()));
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));

    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(no_flip_ra_hours(), 20.0));
    // One GOTO per axis: muting after the first would fail the dispatch, not the completion poll.
    REQUIRE(wait_until([&] { return st->goto_count.load() >= 2; }, 5000));
    st->mute.store(true);  // The motor controllers stop answering MC_SLEW_DONE.

    std::string message;
    // The poll's link fault may be latched before the slew body stores its own error: wait for the stored one.
    REQUIRE(wait_until(
        [&] {
            return read_slewing(*driver, &message) == SlewingRead::Threw &&
                   message.find("Slew completion polling failed") != std::string::npos;
        },
        10000));
    CHECK(read_slewing(*driver) == SlewingRead::Threw);
    driver->set_connected(false);
}

TEST_CASE("Celestron async - invalid motor-controller completion status is rejected",
          "[celestron][telescope][async][slewfailure]") {
    auto st = std::make_shared<FakeCelestronState>();
    st->firmware_major.store(0);
    st->firmware_minor.store(0);  // no usable HC: use MC_GOTO_FAST and MC_SLEW_DONE
    alpacacore::test::FakeMountServer server(celestron_responder(st));
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::celestron::create_celestron_telescope(0, endpoint(server.port()));
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));

    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(no_flip_ra_hours(), 20.0));
    REQUIRE(wait_until([&] { return st->goto_count.load() > 0; }, 5000));
    st->invalid_mc_slew_status.store(true);
    std::string message;
    REQUIRE(wait_until([&] { return read_slewing(*driver, &message) == SlewingRead::Threw; }, 10000));
    CHECK(message.find("Motor-controller slew completion query returned an invalid response") != std::string::npos);
    driver->set_connected(false);
}

TEST_CASE("Celestron async - complete HC status replies are validated", "[celestron][telescope][async][slewfailure]") {
    for (const int malformed : {1, 2}) {
        auto st = std::make_shared<FakeCelestronState>();
        st->hold_slew.store(true);
        alpacacore::test::FakeMountServer server(celestron_responder(st));
        REQUIRE(server.ok());
        auto driver = alpacacore::vendor::celestron::create_celestron_telescope(0, endpoint(server.port()));
        REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));

        REQUIRE_NOTHROW(driver->slew_to_coordinates_async(no_flip_ra_hours(), 20.0));
        REQUIRE(wait_until([&] { return st->goto_count.load() > 0; }, 5000));
        st->malformed_slew_status.store(malformed);
        std::string message;
        REQUIRE(wait_until([&] { return read_slewing(*driver, &message) == SlewingRead::Threw; }, 10000));
        CHECK(st->slew_status_polls.load() > 0);
        CHECK(message.find("invalid response") != std::string::npos);
        driver->set_connected(false);
    }
}

TEST_CASE("Celestron async - slew timeout is a persistent failure", "[celestron][telescope][async][slewfailure]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = std::make_shared<FakeCelestronState>();
    st->clock = &clock;
    st->hold_slew.store(true);
    alpacacore::test::FakeMountServer server(celestron_responder(st));
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));

    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(no_flip_ra_hours(), 20.0));
    REQUIRE(wait_until([&] { return st->goto_count.load() > 0; }, 5000));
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
    auto st = std::make_shared<FakeCelestronState>();
    st->clock = &clock;
    alpacacore::test::FakeMountServer server(celestron_responder(st));
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    REQUIRE_NOTHROW(driver->set_tracking(true));

    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(no_flip_ra_hours(), 20.0));
    REQUIRE(wait_until([&] { return st->goto_count.load() > 0; }, 5000));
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
    auto st = std::make_shared<FakeCelestronState>();
    st->clock = &clock;
    alpacacore::test::FakeMountServer server(celestron_responder(st));
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    REQUIRE_NOTHROW(driver->set_tracking(true));

    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(no_flip_ra_hours(), 20.0));
    REQUIRE(wait_until([&] { return st->goto_count.load() > 0; }, 5000));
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
    auto st = std::make_shared<FakeCelestronState>();
    alpacacore::test::FakeMountServer server(celestron_responder(st));
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::celestron::create_celestron_telescope(0, endpoint(server.port()));
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));

    st->reject_goto.store(true);
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(no_flip_ra_hours(), 20.0));
    REQUIRE(wait_until([&] { return read_slewing(*driver) == SlewingRead::Threw; }, 10000));

    REQUIRE_NOTHROW(driver->abort_slew());
    CHECK(read_slewing(*driver) == SlewingRead::False);
    driver->set_connected(false);
}

TEST_CASE("Celestron async - AbortSlew fences a pending GOTO", "[celestron][telescope][async][abort]") {
    auto st = std::make_shared<FakeCelestronState>();
    alpacacore::test::FakeMountServer server(celestron_responder(st));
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

TEST_CASE("Celestron AbortSlew - a stop failure still reaps the cancelled slew task",
          "[celestron][telescope][async][abort]") {
    auto st = std::make_shared<FakeCelestronState>();
    alpacacore::test::FakeMountServer server(celestron_responder(st));
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::celestron::create_celestron_telescope(0, endpoint(server.port()));
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    REQUIRE(server.drop_connections());
    CHECK_THROWS_AS(driver->abort_slew(), alpacacore::AlpacaException);

    REQUIRE_NOTHROW(driver->set_connected(false));
    REQUIRE_NOTHROW(driver->set_connected(true));
    const int before = st->goto_count.load();
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(no_flip_ra_hours(), 20.0));
    CHECK(wait_until([&] { return st->goto_count.load() > before; }, 5000));
    driver->set_connected(false);
}

namespace {

std::shared_ptr<std::atomic<int>> refuse_slot_threads(alpacacore::TelescopeDriver& driver) {
    auto attempts = std::make_shared<std::atomic<int>>(0);
    alpacacore::vendor::celestron::set_slew_spawn_for_testing(driver, [attempts](std::function<void()>) -> std::thread {
        ++*attempts;
        throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
    });
    return attempts;
}

// Starts a goto and lets it dispatch, then issues `second` while the slot's
// thread factory refuses (EAGAIN). The initiator has by then cancelled the
// goto body in flight, so nobody else will stop the mount: the refusal path
// has to cancel the GOTO itself and publish the AbortSlew state.
void refused_slot_start_stops_mount(const std::function<void(alpacacore::TelescopeDriver&)>& second) {
    alpacacore::test::FakeTaskClock clock;
    auto st = std::make_shared<FakeCelestronState>();
    st->clock = &clock;
    alpacacore::test::FakeMountServer server(celestron_responder(st));
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::celestron::create_celestron_telescope_with_site(
        0, endpoint(server.port()), std::nullopt, std::nullopt, std::nullopt, std::nullopt,
        alpacacore::vendor::celestron::CelestronAlignmentSetting::Auto, clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));

    driver->slew_to_coordinates_async(no_flip_ra_hours(), 20.0);
    REQUIRE(wait_until([&] { return st->goto_count.load() == 1; }, 5000));
    REQUIRE(driver->get_slewing());
    const int cancels_before = st->command_count('M');

    const auto attempts = refuse_slot_threads(*driver);
    CHECK_THROWS_AS(second(*driver), alpacacore::AlpacaException);
    CHECK(attempts->load() == 1);

    CHECK(st->command_count('M') == cancels_before + 1);  // the GOTO was cancelled
    CHECK(read_slewing(*driver) == SlewingRead::False);
    CHECK_FALSE(driver->get_at_park());
    CHECK_FALSE(driver->get_at_home());
    driver->set_connected(false);
}

// A refused start that replaced nothing in the slot must put back every field
// the initiator's locked block wrote, not only Slewing: a MoveAxis in motion
// stays reported as Slewing (no stop is sent, so the axis is still driven).
void refused_start_keeps_move_axis(
    const std::function<void(FakeCelestronState&, alpacacore::TelescopeDriver&)>& second) {
    alpacacore::test::FakeTaskClock clock;
    auto st = std::make_shared<FakeCelestronState>();
    st->clock = &clock;
    alpacacore::test::FakeMountServer server(celestron_responder(st));
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::celestron::create_celestron_telescope_with_site(
        0, endpoint(server.port()), std::nullopt, std::nullopt, std::nullopt, std::nullopt,
        alpacacore::vendor::celestron::CelestronAlignmentSetting::Auto, clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    driver->move_axis(0, 0.5);
    REQUIRE(read_slewing(*driver) == SlewingRead::True);
    const int cancels_before = st->command_count('M');
    const int passthrough_before = st->command_count('P');

    const auto attempts = refuse_slot_threads(*driver);
    CHECK_THROWS_AS(second(*st, *driver), alpacacore::AlpacaException);
    CHECK(attempts->load() == 1);

    CHECK(st->command_count('M') == cancels_before);  // nothing in the slot: nothing to cancel
    CHECK(st->command_count('P') == passthrough_before);
    CHECK(read_slewing(*driver) == SlewingRead::True);  // axis 0 is still driven
    driver->set_connected(false);
}

}  // namespace

TEST_CASE("Celestron slot - a refused goto start keeps a MoveAxis in motion reported",
          "[celestron][telescope][async][slot]") {
    refused_start_keeps_move_axis([](FakeCelestronState&, alpacacore::TelescopeDriver& d) {
        d.slew_to_coordinates_async(no_flip_ra_hours(), 25.0);
    });
}

TEST_CASE("Celestron slot - a refused park start keeps a MoveAxis in motion reported",
          "[celestron][telescope][async][slot]") {
    refused_start_keeps_move_axis([](FakeCelestronState& st, alpacacore::TelescopeDriver& d) {
        keep_current_park_on_same_pier(st, d);
        d.park();
    });
}

TEST_CASE("Celestron slot - a refused park start keeps AtHome after FindHome", "[celestron][telescope][async][slot]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = std::make_shared<FakeCelestronState>();
    st->clock = &clock;
    alpacacore::test::FakeMountServer server(celestron_responder(st));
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

    keep_current_park_on_same_pier(*st, *driver);
    const auto attempts = refuse_slot_threads(*driver);
    CHECK_THROWS_AS(driver->park(), alpacacore::AlpacaException);
    CHECK(attempts->load() == 1);

    CHECK(driver->get_at_home());
    CHECK_FALSE(driver->get_at_park());
    driver->set_connected(false);
}

TEST_CASE("Celestron slot - a refused goto start stops the mount when it replaced a goto",
          "[celestron][telescope][async][slot]") {
    refused_slot_start_stops_mount(
        [](alpacacore::TelescopeDriver& d) { d.slew_to_coordinates_async(no_flip_ra_hours(), 25.0); });
}

TEST_CASE("Celestron slot - a refused park start stops the mount when it replaced a goto",
          "[celestron][telescope][async][slot]") {
    // The fake publishes the in-flight GoTo target on pier W immediately, and Park reads it from the handset.
    refused_slot_start_stops_mount([](alpacacore::TelescopeDriver& d) { d.park(); });
}

TEST_CASE("Celestron slot - a refused goto start on an idle mount cancels nothing",
          "[celestron][telescope][async][slot]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = std::make_shared<FakeCelestronState>();
    st->clock = &clock;
    alpacacore::test::FakeMountServer server(celestron_responder(st));
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::celestron::create_celestron_telescope_with_site(
        0, endpoint(server.port()), std::nullopt, std::nullopt, std::nullopt, std::nullopt,
        alpacacore::vendor::celestron::CelestronAlignmentSetting::Auto, clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    const int cancels_before = st->command_count('M');

    const auto attempts = refuse_slot_threads(*driver);
    CHECK_THROWS_AS(driver->slew_to_coordinates_async(no_flip_ra_hours(), 20.0), alpacacore::AlpacaException);
    CHECK(attempts->load() == 1);
    keep_current_park_on_same_pier(*st, *driver);
    CHECK_THROWS_AS(driver->park(), alpacacore::AlpacaException);
    CHECK(attempts->load() == 2);

    CHECK(st->command_count('M') == cancels_before);  // nothing was in flight: nothing to stop
    CHECK(st->goto_count.load() == 0);
    CHECK(read_slewing(*driver) == SlewingRead::False);
    CHECK_FALSE(driver->get_at_park());
    driver->set_connected(false);
}

TEST_CASE("Celestron async - MoveAxis owns motion after superseding an async slew",
          "[celestron][telescope][async][ownership]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = std::make_shared<FakeCelestronState>();
    st->clock = &clock;
    alpacacore::test::FakeMountServer server(celestron_responder(st));
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::celestron::create_celestron_telescope_with_site(
        0, endpoint(server.port()), std::nullopt, std::nullopt, std::nullopt, std::nullopt,
        alpacacore::vendor::celestron::CelestronAlignmentSetting::Auto, clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    driver->set_tracking(true);

    const int before = st->goto_count.load();
    driver->slew_to_coordinates_async(no_flip_ra_hours(), 20.0);
    REQUIRE(wait_until([&] { return st->goto_count.load() > before; }, 3000));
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
    auto st = std::make_shared<FakeCelestronState>();
    st->clock = &clock;
    alpacacore::test::FakeMountServer server(celestron_responder(st));
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::celestron::create_celestron_telescope_with_site(
        0, endpoint(server.port()), std::nullopt, std::nullopt, std::nullopt, std::nullopt,
        alpacacore::vendor::celestron::CelestronAlignmentSetting::Auto, clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    driver->set_tracking(true);
    const int tracking_writes_before = st->command_count('T');

    const int before = st->goto_count.load();
    driver->slew_to_coordinates_async(no_flip_ra_hours(), 20.0);
    REQUIRE(wait_until([&] { return st->goto_count.load() > before; }, 3000));
    // #2518: wait for the blocking slew's own GOTO before stepping time, so the displaced body cannot land
    // and restore tracking first. run_virtual also reports a dispatch exception on the test thread.
    run_virtual(
        clock, [&] { driver->slew_to_coordinates(no_flip_ra_hours(), 22.0); },
        [&] { return st->goto_count.load() > before + 1; });
    const int tracking_writes_after_sync = st->command_count('T');
    // Virtual time past any stray tail of the reaped task.
    clock.advance(std::chrono::milliseconds(200));
    clock.wait_for_woken_settled(std::chrono::seconds(2));

    CHECK(tracking_writes_after_sync == tracking_writes_before + 1);
    CHECK(st->command_count('T') == tracking_writes_after_sync);
    driver->set_connected(false);
}

TEST_CASE("Celestron PulseGuide - overlapping axes keep independent pulse chains",
          "[celestron][telescope][pulseguiding][ownership]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = std::make_shared<FakeCelestronState>();
    st->clock = &clock;
    alpacacore::test::FakeMountServer server(celestron_responder(st));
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
    const auto parked_before = clock.waiter_count();
    driver->pulse_guide(2, 8000);  // East: RA chain continues beyond the 2.55 s hardware limit.
    driver->pulse_guide(0, 3500);  // North: must not cancel RA's remaining chunks.
    // Both chains must be parked on the clock before it moves: the pulses end on virtual time since their start, so
    // a clock that runs ahead of a chain still on the socket ends them before the checks below.
    REQUIRE(wait_until([&] { return clock.waiter_count() >= parked_before + 2; }, 5000));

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
    auto st = std::make_shared<FakeCelestronState>();
    st->clock = &clock;
    alpacacore::test::FakeMountServer server(celestron_responder(st));
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::celestron::create_celestron_telescope_with_site(
        0, endpoint(server.port()), std::nullopt, std::nullopt, std::nullopt, std::nullopt,
        alpacacore::vendor::celestron::CelestronAlignmentSetting::Auto, clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    REQUIRE(driver->get_can_pulse_guide());

    const int ra_before = st->guide_command_count(0);
    const auto parked_before = clock.waiter_count();
    driver->pulse_guide(2, 6000);  // RA pulse is still chaining after its first hardware chunk.
    driver->move_axis(1, 0.0);     // A Dec-axis stop must not cancel the RA pulse.
    REQUIRE(wait_until([&] { return clock.waiter_count() >= parked_before + 1; }, 5000));  // as above

    CHECK(advance_until(
        clock, [&] { return st->guide_command_count(0) >= ra_before + 2; }, std::chrono::milliseconds(250)));
    driver->set_connected(false);
}

TEST_CASE("Celestron AbortSlew - stops each active pulse chain before returning",
          "[celestron][telescope][pulseguiding][abort]") {
    for (const int direction : {0, 2}) {
        alpacacore::test::FakeTaskClock clock;
        auto st = std::make_shared<FakeCelestronState>();
        alpacacore::test::FakeMountServer server(celestron_responder(st));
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
        auto st = std::make_shared<FakeCelestronState>();
        alpacacore::test::FakeMountServer server(celestron_responder(st));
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
        st->shifted_position.store(true);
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
    auto st = std::make_shared<FakeCelestronState>();
    st->clock = &clock;
    alpacacore::test::FakeMountServer server(celestron_responder(st));
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    REQUIRE_NOTHROW(driver->set_tracking(true));
    if (guiding) REQUIRE_NOTHROW(driver->pulse_guide(0, 25000));
    REQUIRE(driver->get_is_pulse_guiding() == guiding);
    const double altitude = driver->get_altitude();
    // The status poll reads the mount (the getters serve its frame): pause its own ticks and drive it.
    alpacacore::vendor::celestron::set_status_poll_paused_for_testing(*driver, true);
    st->mute.store(true);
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
    st->mute.store(false);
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
    auto st = std::make_shared<FakeCelestronState>();
    st->clock = &clock;
    alpacacore::test::FakeMountServer server(celestron_responder(st));
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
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
    st->mute.store(true);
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
    CHECK(driver->get_connected());
    CHECK(driver->get_can_pulse_guide());
    CHECK_FALSE(driver->get_name().empty());
    for (const auto& value : driver->get_device_state()) {
        CHECK(value.name == "TimeStamp");
    }
    st->mute.store(false);  // replies work again, but no status poll has cleared the latch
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
    auto st = std::make_shared<FakeCelestronState>();
    alpacacore::test::FakeMountServer server(celestron_responder(st));
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::celestron::create_celestron_telescope_with_site(
        0, endpoint(server.port()), std::nullopt, std::nullopt, std::nullopt, std::nullopt,
        alpacacore::vendor::celestron::CelestronAlignmentSetting::Auto, clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    // The status poll reads the mount (the getters serve its frame): pause its own ticks and drive it.
    alpacacore::vendor::celestron::set_status_poll_paused_for_testing(*driver, true);
    const double ra = driver->get_right_ascension();
    st->mute.store(true);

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
    st->mute.store(false);
    alpacacore::vendor::celestron::poll_status_now_for_testing(*driver);
    CHECK(std::abs(driver->get_right_ascension() - ra) < 1e-6);
    CHECK(driver->get_link_fault().empty());

    // One failed poll after the recovery starts the count again: no fault, the frame is served.
    st->mute.store(true);
    alpacacore::vendor::celestron::poll_status_now_for_testing(*driver);
    CHECK(driver->get_link_fault().empty());
    CHECK(std::abs(driver->get_right_ascension() - ra) < 1e-6);
    st->mute.store(false);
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
        auto st = std::make_shared<FakeCelestronState>();
        st->model_id.store(expected.model_id);
        st->firmware_major.store(expected.firmware_major);
        st->firmware_minor.store(expected.firmware_minor);
        alpacacore::test::FakeMountServer server(celestron_responder(st));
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

    auto st = std::make_shared<FakeCelestronState>();
    st->model_id.store(0xff);  // unknown model has no trustworthy alignment-mode mapping
    alpacacore::test::FakeMountServer server(celestron_responder(st));
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::celestron::create_celestron_telescope(0, endpoint(server.port()));
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    CHECK_THROWS_AS(driver->get_alignment_mode(), alpacacore::AlpacaException);
    CHECK_THROWS_AS(driver->set_tracking(true), alpacacore::AlpacaException);
    driver->set_connected(false);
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
        auto st = std::make_shared<FakeCelestronState>();
        st->model_id.store(expected.model_id);
        alpacacore::test::FakeMountServer server(celestron_responder(st));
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
        auto st = std::make_shared<FakeCelestronState>();
        st->clock = &clock;
        alpacacore::test::FakeMountServer server(celestron_responder(st));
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
                keep_current_park_on_same_pier(*st, *driver);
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
    alpacacore::test::FakeTaskClock clock;
    auto st = std::make_shared<FakeCelestronState>();
    alpacacore::test::FakeMountServer server(celestron_responder(st));
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::celestron::create_celestron_telescope_with_site(
        0, endpoint(server.port()), std::nullopt, std::nullopt, std::nullopt, std::nullopt,
        alpacacore::vendor::celestron::CelestronAlignmentSetting::Auto, clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));

    // Nothing is parked on the clock yet, so the pulse task below is the first thread at the hook.
    REQUIRE(clock.waiter_count() == 0);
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
    driver->pulse_guide(0, 4000);  // North: longer than one 2.55 s chunk, so a chained task parks on the clock
    REQUIRE(wait_until([&] { return at_window.load(); }, 3000));

    // The superseding pulse reaps the parked one: cancel, notify, join.
    std::atomic<bool> reaped{false};
    std::thread reaper([&] {
        driver->pulse_guide(0, 300);
        reaped.store(true);
    });
    CHECK(wait_until([&] { return reaped.load(); }, 2000));

    // Whatever happened, reaching the timer's deadline wakes it, so the case ends instead of hanging in a join.
    clock.advance(std::chrono::seconds(5));
    reaper.join();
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

// The rate-0 fixed-rate moves the fake recorded for `axis` (device 0x10 RA, 0x11 Dec; ops 0x24/0x25, rate byte 0;
// one stop sends both).
int axis_stop_count(FakeCelestronState& st, int axis) {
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
    auto st = std::make_shared<FakeCelestronState>();
    st->clock = &clock;
    alpacacore::test::FakeMountServer server(celestron_responder(st));
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    const int axis = GENERATE(0, 1);

    REQUIRE_NOTHROW(driver->move_axis(axis, 1.0));
    const int stops_before = axis_stop_count(*st, axis);
    step_virtual(clock, std::chrono::seconds(58));
    CHECK(read_slewing(*driver) == SlewingRead::True);  // short of the bound: still running
    CHECK(axis_stop_count(*st, axis) == stops_before);
    step_virtual(clock, std::chrono::seconds(4));
    std::string message;
    CHECK(read_slewing(*driver, &message) == SlewingRead::Threw);
    CHECK(message.find("ran 60 s with no new MoveAxis") != std::string::npos);
    CHECK(axis_stop_count(*st, axis) > stops_before);
    // The next motion command clears it.
    REQUIRE_NOTHROW(driver->move_axis(axis, 0.0));
    CHECK(read_slewing(*driver) == SlewingRead::False);
    driver->set_connected(false);
}

// #2409 review: the poll retries a failed cap stop every tick until one lands; the failure is logged at ERROR once per
// overdue MoveAxis, not once a second.
TEST_CASE("Celestron MoveAxis - a cap stop that keeps failing is logged once",
          "[celestron][telescope][async][goto-safety]") {
    std::atomic<int> stop_errors{0};
    struct SinkGuard {
        alpacacore::logging::LogSink previous = alpacacore::logging::get_log_sink();
        ~SinkGuard() { alpacacore::logging::set_log_sink(previous); }
    } sink_guard;
    alpacacore::logging::set_log_sink(
        [&](alpacacore::logging::LogLevel level, std::string_view component, std::string_view message) {
            if (level == alpacacore::logging::LogLevel::Error && component == "Celestron" &&
                message.find("with no new MoveAxis") != std::string_view::npos &&
                message.find("the stop failed") != std::string_view::npos) {
                ++stop_errors;
            }
        });
    alpacacore::test::FakeTaskClock clock;
    auto st = std::make_shared<FakeCelestronState>();
    st->clock = &clock;
    alpacacore::test::FakeMountServer server(celestron_responder(st));
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));

    REQUIRE_NOTHROW(driver->move_axis(0, 1.0));
    step_virtual(clock, std::chrono::seconds(59));
    st->mute.store(true);  // every stop from here on goes unanswered
    step_virtual(clock, std::chrono::seconds(6));
    st->mute.store(false);
    CHECK(stop_errors.load() == 1);
    // The stop was retried on later ticks, not only sent once.
    CHECK(st->muted_ra_stops.load() >= 2);
    driver->set_connected(false);
}

TEST_CASE("Celestron MoveAxis - each new MoveAxis starts the 60 s bound again",
          "[celestron][telescope][async][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = std::make_shared<FakeCelestronState>();
    st->clock = &clock;
    alpacacore::test::FakeMountServer server(celestron_responder(st));
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));

    REQUIRE_NOTHROW(driver->move_axis(0, 1.0));
    step_virtual(clock, std::chrono::seconds(40));
    REQUIRE_NOTHROW(driver->move_axis(0, 1.0));  // a client renewing its move
    const int stops_before = axis_stop_count(*st, 0);
    step_virtual(clock, std::chrono::seconds(40));  // 80 s after the first MoveAxis, 40 s after the second
    CHECK(read_slewing(*driver) == SlewingRead::True);
    CHECK(axis_stop_count(*st, 0) == stops_before);
    step_virtual(clock, std::chrono::seconds(22));
    CHECK(read_slewing(*driver) == SlewingRead::Threw);
    CHECK(axis_stop_count(*st, 0) > stops_before);
    driver->set_connected(false);
}

// #2409 (#2396 AB-10): a site or time write changes the handset's pointing and limit maths, so none goes out while a
// motion the driver started runs: a MoveAxis on either axis, or a GOTO.
TEST_CASE("Celestron site - site and time writes are refused while the mount moves",
          "[celestron][telescope][async][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;  // AbortSlew's verified stop waits on the task clock (decision 0005)
    auto st = std::make_shared<FakeCelestronState>();
    st->clock = &clock;
    alpacacore::test::FakeMountServer server(celestron_responder(st));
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
        st->hold_slew.store(true);
        REQUIRE_NOTHROW(driver->slew_to_coordinates_async(no_flip_ra_hours(), 20.0));
        REQUIRE(wait_until([&] { return st->goto_count.load() > 0; }, 5000));
        CHECK(writes_refused());
        REQUIRE_NOTHROW(driver->abort_slew());
        st->hold_slew.store(false);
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

// #2409: the shared landing gate. A GOTO the hand controller reports done but that came to rest far from its target
// (refused, stopped at a limit, never run) is a failure Slewing raises, and the mount is stopped, on the async and the
// blocking slew alike. The fake's landing model keeps the old position (1.75 h, +45 deg) when miss_landing is set.
TEST_CASE("Celestron GOTO - a GOTO that comes to rest far from its target fails through Slewing",
          "[celestron][telescope][async][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = std::make_shared<FakeCelestronState>();
    st->clock = &clock;
    alpacacore::test::FakeMountServer server(celestron_responder(st));
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    st->miss_landing.store(true);
    std::string message;

    SECTION("an async slew") {
        REQUIRE_NOTHROW(driver->slew_to_coordinates_async(no_flip_ra_hours(), 20.0));
        REQUIRE(wait_until([&] { return st->goto_count.load() > 0; }, 5000));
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
    CHECK(st->cancel_goto_count.load() >= 1);  // the mount was stopped
    driver->set_connected(false);
}

// #2409: a GOTO the hand controller lands on target is not failed by the gate.
TEST_CASE("Celestron GOTO - a GOTO that comes to rest on its target completes",
          "[celestron][telescope][async][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = std::make_shared<FakeCelestronState>();
    st->clock = &clock;
    alpacacore::test::FakeMountServer server(celestron_responder(st));
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(no_flip_ra_hours(), 20.0));
    REQUIRE(wait_until([&] { return st->goto_count.load() > 0; }, 5000));
    REQUIRE(advance_until(clock, [&] { return read_slewing(*driver) != SlewingRead::True; }));
    CHECK(read_slewing(*driver) == SlewingRead::False);
    CHECK(std::abs(driver->get_declination() - 20.0) < 0.1);
    CHECK(st->cancel_goto_count.load() == 0);
    driver->set_connected(false);
}

// #2409: the hand controller answers a GOTO with '#'. Any other reply is not a confirmed GOTO: the slew fails through
// Slewing and the mount is stopped, instead of the driver waiting for a GOTO that may never have started.
TEST_CASE("Celestron GOTO - a GOTO reply other than # is not a confirmed GOTO",
          "[celestron][telescope][async][goto-safety]") {
    auto st = std::make_shared<FakeCelestronState>();
    alpacacore::test::FakeMountServer server(celestron_responder(st));
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::celestron::create_celestron_telescope(0, endpoint(server.port()));
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    st->odd_goto_reply.store(true);
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(no_flip_ra_hours(), 20.0));
    std::string message;
    REQUIRE(wait_until([&] { return read_slewing(*driver, &message) != SlewingRead::True; }, 10000));
    CHECK(read_slewing(*driver, &message) == SlewingRead::Threw);
    CHECK(message.find("not confirmed") != std::string::npos);
    CHECK(st->cancel_goto_count.load() >= 1);
    driver->set_connected(false);
}

// #2409, the shared verified stop: an AbortSlew whose stop the mount ignores is sent again, three stops in all, and
// Slewing then raises util::kStopNotVerifiedText instead of reporting a stopped mount.
TEST_CASE("Celestron AbortSlew - a stop the mount ignores is sent three times and Slewing raises it",
          "[celestron][telescope][async][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = std::make_shared<FakeCelestronState>();
    st->clock = &clock;
    st->hold_slew.store(true);
    alpacacore::test::FakeMountServer server(celestron_responder(st));
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(no_flip_ra_hours(), 20.0));
    REQUIRE(wait_until([&] { return st->goto_count.load() > 0; }, 5000));
    st->ignore_cancels.store(1000);
    REQUIRE_NOTHROW(driver->abort_slew());
    std::string message;
    REQUIRE(advance_until(clock, [&] { return read_slewing(*driver, &message) != SlewingRead::True; }));
    CHECK(read_slewing(*driver, &message) == SlewingRead::Threw);
    CHECK(message == alpacacore::util::kStopNotVerifiedText);
    CHECK(st->cancel_goto_count.load() == 3);
    driver->set_connected(false);
}

TEST_CASE("Celestron AbortSlew - a lost stop is sent again and the abort verifies",
          "[celestron][telescope][async][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = std::make_shared<FakeCelestronState>();
    st->clock = &clock;
    st->hold_slew.store(true);
    alpacacore::test::FakeMountServer server(celestron_responder(st));
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(no_flip_ra_hours(), 20.0));
    REQUIRE(wait_until([&] { return st->goto_count.load() > 0; }, 5000));
    st->ignore_cancels.store(1);  // the first stop is lost
    REQUIRE_NOTHROW(driver->abort_slew());
    REQUIRE(advance_until(clock, [&] { return read_slewing(*driver) != SlewingRead::True; }));
    CHECK(read_slewing(*driver) == SlewingRead::False);
    CHECK(st->cancel_goto_count.load() == 2);
    driver->set_connected(false);
}

// #2409 (handset mount: every Sync bounded, the #2409 Decisions (2026-11-24)): a Sync that would move the pointing more
// than util::kMaxSyncOffsetDegrees from where the mount reports it is refused with InvalidValue and sends nothing.
// The fake reports RA 1.75 h, Dec +45 deg.
TEST_CASE("Celestron Sync - a Sync more than 5 degrees from the mount's position is refused",
          "[celestron][telescope][async][goto-safety]") {
    auto st = std::make_shared<FakeCelestronState>();
    alpacacore::test::FakeMountServer server(celestron_responder(st));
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

// #2409 (#2396 AB-10): the motion check and the site or time write are one step to the motion initiators. A GOTO
// started between the check and the write waits for the write; it never reaches the mount first.
TEST_CASE("Celestron site - a GOTO started after the motion check does not reach the mount before the write",
          "[celestron][telescope][async][goto-safety]") {
    auto st = std::make_shared<FakeCelestronState>();
    alpacacore::test::FakeMountServer server(celestron_responder(st));
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::celestron::create_celestron_telescope(0, endpoint(server.port()));
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    const int writer = GENERATE(0, 1, 2);
    std::thread slewer;
    std::atomic<bool> fired{false};
    alpacacore::vendor::celestron::set_clock_resync_hook_for_testing(
        *driver, [&](alpacacore::vendor::celestron::ClockResyncStep step) {
            if (step != alpacacore::vendor::celestron::ClockResyncStep::ClientWriting || fired.exchange(true)) return;
            slewer = std::thread([&] {
                try {
                    driver->slew_to_coordinates_async(no_flip_ra_hours(), 20.0);
                } catch (...) {  // NOLINT(bugprone-empty-catch): the ledger below is the check
                }
            });
            (void)wait_until([&] { return st->goto_count.load() > 0; }, 1500);
        });
    if (writer == 0) REQUIRE_NOTHROW(driver->set_site_latitude(10.0));
    if (writer == 1) REQUIRE_NOTHROW(driver->set_site_longitude(10.0));
    if (writer == 2) REQUIRE_NOTHROW(driver->set_utc_date(std::chrono::system_clock::now()));
    REQUIRE(fired.load());
    slewer.join();
    alpacacore::vendor::celestron::set_clock_resync_hook_for_testing(*driver, nullptr);
    CHECK(st->goto_count_at_write.load() == 0);                          // the write reached the mount before the GOTO
    CHECK(wait_until([&] { return st->goto_count.load() > 0; }, 5000));  // and the GOTO went out after it
    driver->set_connected(false);
}

// #2409: the site and time writes are refused while a Park or a FindHome the driver started runs.
TEST_CASE("Celestron site - site and time writes are refused during a Park and a FindHome",
          "[celestron][telescope][async][goto-safety]") {
    auto st = std::make_shared<FakeCelestronState>();
    alpacacore::test::FakeMountServer server(celestron_responder(st));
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
        keep_current_park_on_same_pier(*st, *driver);
        st->hold_slew.store(true);
        REQUIRE_NOTHROW(driver->park());
        REQUIRE(wait_until([&] { return st->goto_count.load() > 0; }, 5000));
        CHECK(writes_refused());
        st->hold_slew.store(false);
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
void stop_sibling_after_held_goto(alpacacore::test::FakeTaskClock& clock, FakeCelestronState& st,
                                  alpacacore::TelescopeDriver& driver, bool park, int ignored) {
    st.hold_slew.store(true);
    if (park) {
        keep_current_park_on_same_pier(st, driver);
        REQUIRE_NOTHROW(driver.park());
    } else {
        REQUIRE_NOTHROW(driver.slew_to_coordinates_async(no_flip_ra_hours(), 20.0));
    }
    REQUIRE(wait_until([&] { return st.goto_count.load() > 0; }, 5000));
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
    auto st = std::make_shared<FakeCelestronState>();
    st->clock = &clock;
    alpacacore::test::FakeMountServer server(celestron_responder(st));
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    stop_sibling_after_held_goto(clock, *st, *driver, false, 1000);
    std::string message;
    CHECK(read_slewing(*driver, &message) == SlewingRead::Threw);
    CHECK(message == alpacacore::util::kStopNotVerifiedText);
    CHECK(st->cancel_goto_count.load() == 3);
    driver->set_connected(false);
}

TEST_CASE("Celestron MoveAxis - a lost stop during a GOTO is sent again and verifies",
          "[celestron][telescope][async][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = std::make_shared<FakeCelestronState>();
    st->clock = &clock;
    alpacacore::test::FakeMountServer server(celestron_responder(st));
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
    auto st = std::make_shared<FakeCelestronState>();
    st->clock = &clock;
    alpacacore::test::FakeMountServer server(celestron_responder(st));
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    stop_sibling_after_held_goto(clock, *st, *driver, true, 1000);
    std::string message;
    CHECK(read_slewing(*driver, &message) == SlewingRead::Threw);
    CHECK(message == alpacacore::util::kStopNotVerifiedText);
    CHECK(st->cancel_goto_count.load() == 3);
    CHECK_FALSE(driver->get_at_park());
    driver->set_connected(false);
}

TEST_CASE("Celestron Unpark - a lost stop of a Park is sent again and verifies",
          "[celestron][telescope][async][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = std::make_shared<FakeCelestronState>();
    st->clock = &clock;
    alpacacore::test::FakeMountServer server(celestron_responder(st));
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
                                   FakeCelestronState& st, alpacacore::TelescopeDriver& driver) {
    st.reject_goto.store(true);
    st.first_cancel_delay_ms.store(800);  // under the 1 s reply timeout: the failure stop is acknowledged, late
    REQUIRE_NOTHROW(start(driver));
    REQUIRE(wait_until([&] { return read_slewing(driver) == SlewingRead::Threw; }, 10000));
    // The failure stop's cancel is on the wire, not yet answered. A Park body can store its error before it sends the
    // cancel (seen on arm64 CI), so wait for the cancel itself; its 800 ms late answer still leaves the window open.
    REQUIRE(wait_until([&] { return st.cancel_goto_count.load() == 1; }, 2000));
    REQUIRE_NOTHROW(takeover(driver));
    return read_slewing(driver);
}
}  // namespace

TEST_CASE("Celestron AbortSlew - after a refused GOTO, an AbortSlew during its failure stop reads stopped at once",
          "[celestron][telescope][async][goto-safety]") {
    auto st = std::make_shared<FakeCelestronState>();
    alpacacore::test::FakeMountServer server(celestron_responder(st));
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::celestron::create_celestron_telescope(0, endpoint(server.port()));
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    CHECK(after_failed_goto_then([](auto& d) { d.slew_to_coordinates_async(no_flip_ra_hours(), 20.0); },
                                 [](auto& d) { d.abort_slew(); }, *st, *driver) == SlewingRead::False);
    driver->set_connected(false);
}

TEST_CASE("Celestron MoveAxis - after a refused GOTO, a stop during its failure stop reads stopped at once",
          "[celestron][telescope][async][goto-safety]") {
    auto st = std::make_shared<FakeCelestronState>();
    alpacacore::test::FakeMountServer server(celestron_responder(st));
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::celestron::create_celestron_telescope(0, endpoint(server.port()));
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    CHECK(after_failed_goto_then([](auto& d) { d.slew_to_coordinates_async(no_flip_ra_hours(), 20.0); },
                                 [](auto& d) { d.move_axis(0, 0.0); }, *st, *driver) == SlewingRead::False);
    driver->set_connected(false);
}

TEST_CASE("Celestron Unpark - after a refused park GOTO, an Unpark during its failure stop reads stopped at once",
          "[celestron][telescope][async][goto-safety]") {
    auto st = std::make_shared<FakeCelestronState>();
    alpacacore::test::FakeMountServer server(celestron_responder(st));
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::celestron::create_celestron_telescope(0, endpoint(server.port()));
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    keep_current_park_on_same_pier(*st, *driver);
    CHECK(after_failed_goto_then([](auto& d) { d.park(); }, [](auto& d) { d.unpark(); }, *st, *driver) ==
          SlewingRead::False);
    driver->set_connected(false);
}

// #2409: the pass-through motor GOTO (MC_GOTO_FAST, used with no hand controller and for a forced flip) is acknowledged
// with '#' alone too; any other reply is not a confirmed GOTO.
TEST_CASE("Celestron GOTO - a motor-controller GOTO reply other than # is not a confirmed GOTO",
          "[celestron][telescope][async][goto-safety]") {
    auto st = std::make_shared<FakeCelestronState>();
    st->firmware_major.store(0);
    st->firmware_minor.store(0);  // no usable HC: the slew uses MC_GOTO_FAST
    alpacacore::test::FakeMountServer server(celestron_responder(st));
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::celestron::create_celestron_telescope(0, endpoint(server.port()));
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    st->odd_goto_reply.store(true);
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(no_flip_ra_hours(), 20.0));
    std::string message;
    REQUIRE(wait_until([&] { return read_slewing(*driver, &message) != SlewingRead::True; }, 10000));
    CHECK(read_slewing(*driver, &message) == SlewingRead::Threw);
    CHECK(message.find("not confirmed") != std::string::npos);
    CHECK(wait_until([&] { return st->cancel_goto_count.load() >= 1; }, 3000));  // the unconfirmed GOTO got a stop
    driver->set_connected(false);
}

// #2409: the landing gate waits for the mount to come to rest, but not past the 120 s slew timeout: a mount that never
// holds still after its GOTO flag dropped fails through Slewing.
TEST_CASE("Celestron GOTO - a mount that never comes to rest after its GOTO fails at the 120 s timeout",
          "[celestron][telescope][async][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = std::make_shared<FakeCelestronState>();
    st->clock = &clock;
    alpacacore::test::FakeMountServer server(celestron_responder(st));
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(no_flip_ra_hours(), 20.0));
    REQUIRE(wait_until([&] { return st->goto_count.load() > 0; }, 5000));
    st->unsettled.store(true);
    const auto started = clock.now();
    std::string message;
    REQUIRE(advance_until(
        clock, [&] { return read_slewing(*driver, &message) != SlewingRead::True; }, std::chrono::seconds(1)));
    CHECK(read_slewing(*driver, &message) == SlewingRead::Threw);
    CHECK(message.find("did not come to rest") != std::string::npos);
    CHECK(clock.now() - started <= std::chrono::seconds(125));
    driver->set_connected(false);
}

// #2409: a blocking slew whose landing reads fail reports that failure, keeps it for Slewing and stops the mount.
TEST_CASE("Celestron sync slew - a failed landing read fails the slew and Slewing raises it",
          "[celestron][telescope][async][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = std::make_shared<FakeCelestronState>();
    st->clock = &clock;
    alpacacore::test::FakeMountServer server(celestron_responder(st));
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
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
                st->reject_positions.store(true);  // the GOTO is out: every read from here on fails
                return true;
            });
    } catch (const alpacacore::AlpacaException& ex) {
        thrown = ex.what();
    }
    st->reject_positions.store(false);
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
int motor_sync_count(FakeCelestronState& st) {  // MC_SET_POSITION (0x04) on either motor
    std::lock_guard<std::mutex> lock(st.command_mutex);
    return static_cast<int>(std::count_if(st.commands.begin(), st.commands.end(), [](const std::string& c) {
        return c.size() >= 4 && c[0] == 'P' && static_cast<unsigned char>(c[3]) == 0x04;
    }));
}
}  // namespace

TEST_CASE("Celestron Sync - with no hand controller the first Sync is not bounded and a slew then works",
          "[celestron][telescope][async][goto-safety]") {
    auto st = std::make_shared<FakeCelestronState>();
    st->firmware_major.store(0);
    st->firmware_minor.store(0);  // no usable HC: the Sync writes the motor positions
    alpacacore::test::FakeMountServer server(celestron_responder(st));
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::celestron::create_celestron_telescope(0, endpoint(server.port()));
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    REQUIRE_NOTHROW(driver->sync_to_coordinates(3.75, 15.0));
    CHECK(motor_sync_count(*st) == 2);
    CHECK_NOTHROW(driver->slew_to_coordinates_async(no_flip_ra_hours(), 20.0));
    driver->set_connected(false);
}

TEST_CASE("Celestron Sync - on an unaligned hand controller the first Sync is not bounded and a slew then works",
          "[celestron][telescope][async][goto-safety]") {
    auto st = std::make_shared<FakeCelestronState>();
    st->aligned.store(false);
    alpacacore::test::FakeMountServer server(celestron_responder(st));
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

TEST_CASE("Celestron Sync - an aligned hand controller bounds even its first Sync",
          "[celestron][telescope][async][goto-safety]") {
    auto st = std::make_shared<FakeCelestronState>();
    alpacacore::test::FakeMountServer server(celestron_responder(st));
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
    auto st = std::make_shared<FakeCelestronState>();
    st->aligned.store(false);
    alpacacore::test::FakeMountServer server(celestron_responder(st));
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::celestron::create_celestron_telescope(0, endpoint(server.port()));
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    using alpacacore::test::require_alpaca_error;
    REQUIRE_NOTHROW(driver->sync_to_coordinates(3.75, 15.0));
    require_alpaca_error([&] { driver->sync_to_coordinates(1.75, 15.0); }, alpacacore::AlpacaError::InvalidValue);
    CHECK(st->command_count('s') + st->command_count('S') == 1);
    driver->set_connected(false);
}

// #3091: only chr(0)/chr(1) (binary or ASCII) answers `J`. Any other byte, or no reply, is a failed alignment query,
// so the first Sync stays bounded: a far Sync is refused before anything is sent, the position holds and the slew
// gate stays closed. A near Sync still works, and an explicit chr(0) "unaligned" still sets the reference.
TEST_CASE("Celestron Sync - a malformed or missing alignment reply bounds the first Sync",
          "[celestron][telescope][async][goto-safety]") {
    auto st = std::make_shared<FakeCelestronState>();
    alpacacore::test::FakeMountServer server(celestron_responder(st));
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::celestron::create_celestron_telescope(0, endpoint(server.port()));
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    const int reply = GENERATE(static_cast<int>('?'), 0x7F, -2);
    CAPTURE(reply);
    st->alignment_byte.store(reply);
    const double ra_start = driver->get_right_ascension();
    const double dec_start = driver->get_declination();
    using alpacacore::test::require_alpaca_error;
    require_alpaca_error([&] { driver->sync_to_coordinates(3.75, 15.0); }, alpacacore::AlpacaError::InvalidValue);
    CHECK(st->command_count('s') + st->command_count('S') == 0);
    CHECK(driver->get_right_ascension() == ra_start);
    CHECK(driver->get_declination() == dec_start);
    require_alpaca_error([&] { driver->slew_to_coordinates_async(no_flip_ra_hours(), 20.0); },
                         alpacacore::AlpacaError::InvalidOperation);  // the gate stays closed
    CHECK(st->goto_count.load() == 0);
    REQUIRE_NOTHROW(driver->sync_to_coordinates(1.75, 49.0));
    CHECK(st->command_count('s') + st->command_count('S') == 1);
    driver->set_connected(false);
}

TEST_CASE("Celestron Sync - a binary chr(0) alignment reply leaves the first Sync unbounded",
          "[celestron][telescope][async][goto-safety]") {
    auto st = std::make_shared<FakeCelestronState>();
    st->alignment_byte.store(0);  // the protocol reference's `J` answer for an unaligned hand controller
    alpacacore::test::FakeMountServer server(celestron_responder(st));
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::celestron::create_celestron_telescope(0, endpoint(server.port()));
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    REQUIRE_NOTHROW(driver->sync_to_coordinates(3.75, 15.0));
    CHECK(st->command_count('s') + st->command_count('S') == 1);
    CHECK_NOTHROW(driver->slew_to_coordinates_async(no_flip_ra_hours(), 20.0));
    driver->set_connected(false);
}

#endif  // _WIN32

TEST_CASE("Celestron NexStar CGX and CGX-L use the handset GoTo and verify its landing pier side",
          "[celestron][telescope][goto-safety][nexstar-handset-flip]") {
    const bool asynchronous = GENERATE(false, true);
    const char reported_pier = GENERATE('E', 'W', '?');
    const unsigned char model = GENERATE(23, 24);
    alpacacore::test::FakeTaskClock clock;
    auto st = std::make_shared<FakeCelestronState>();
    st->clock = &clock;
    st->model_id = model;
    const auto respond = celestron_responder(st);
    std::atomic<int> motor_gotos{0};
    alpacacore::test::FakeMountServer server([&](const std::string& command) {
        if (command == "p" && st->goto_count.load() > 0) return std::string{reported_pier, '#'};
        if (command.size() == 8 && command[0] == 'P' && command[3] == '\x02') ++motor_gotos;
        return respond(command);
    });
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    alpacacore::vendor::celestron::set_status_poll_paused_for_testing(*driver, true);
    driver->set_site_latitude(40.0);
    const double ra = std::fmod(no_flip_ra_hours() + 4.0, 24.0);
    REQUIRE(driver->get_destination_side_of_pier(ra, 85.0) == 1);
    alpacacore::test::require_alpaca_error([&] { driver->slew_to_coordinates_async(ra, -85.0); },
                                           alpacacore::AlpacaError::InvalidValue);
    CHECK(st->goto_count.load() == 0);

    std::string failure;
    if (asynchronous) {
        REQUIRE_NOTHROW(driver->slew_to_coordinates_async(ra, 85.0));
        REQUIRE(wait_until([&] { return st->goto_count.load() == 1; }, 3000));
        REQUIRE(advance_until(clock, [&] { return read_slewing(*driver, &failure) != SlewingRead::True; }));
    } else {
        run_virtual(
            clock,
            [&] {
                try {
                    driver->slew_to_coordinates(ra, 85.0);
                } catch (const alpacacore::AlpacaException& e) {
                    failure = e.what();
                }
            },
            [&] { return st->goto_count.load() == 1; });
    }
    CHECK(st->goto_count.load() == 1);
    CHECK(motor_gotos.load() == 0);
    if (reported_pier != '?') {
        CHECK(failure.empty());
        CHECK(driver->get_side_of_pier() == (reported_pier == 'E' ? 1 : 0));
        CHECK_FALSE(driver->get_slewing());
    } else {
        CHECK(failure.find("without a verified landing pier side") != std::string::npos);
        CHECK(read_slewing(*driver) == SlewingRead::Threw);
    }
    driver->set_connected(false);
}

TEST_CASE("Celestron NexStar CGX and CGX-L refuse cross-pier GoTos at southern and equatorial sites",
          "[celestron][telescope][goto-safety][nexstar-handset-flip]") {
    const unsigned char model = GENERATE(23, 24);
    const double latitude = GENERATE(-30.0, 0.0);
    alpacacore::test::FakeTaskClock clock;
    auto st = std::make_shared<FakeCelestronState>();
    st->clock = &clock;
    st->model_id = model;
    alpacacore::test::FakeMountServer server(celestron_responder(st));
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    alpacacore::vendor::celestron::set_status_poll_paused_for_testing(*driver, true);
    driver->set_site_latitude(latitude);
    REQUIRE(driver->get_site_latitude() == latitude);
    const double ra = std::fmod(no_flip_ra_hours() + 4.0, 24.0);
    REQUIRE(driver->get_destination_side_of_pier(ra, -20.0) == 1);
    alpacacore::test::require_alpaca_error([&] { driver->slew_to_coordinates_async(ra, -20.0); },
                                           alpacacore::AlpacaError::InvalidOperation);
    CHECK_FALSE(driver->get_slewing());
    CHECK(st->goto_count.load() == 0);
    driver->set_connected(false);
}

TEST_CASE("Celestron NexStar refuses a cross-pier GoTo on an Advanced VX",
          "[celestron][telescope][goto-safety][nexstar-handset-flip]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = std::make_shared<FakeCelestronState>();
    st->clock = &clock;
    st->model_id = 20;  // Advanced VX
    alpacacore::test::FakeMountServer server(celestron_responder(st));
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    alpacacore::vendor::celestron::set_status_poll_paused_for_testing(*driver, true);
    REQUIRE(driver->get_name() == "Celestron Advanced VX");
    driver->set_site_latitude(40.0);
    REQUIRE(driver->get_site_latitude() == 40.0);
    const double ra = std::fmod(no_flip_ra_hours() + 4.0, 24.0);
    REQUIRE(driver->get_side_of_pier() == 0);
    REQUIRE(driver->get_destination_side_of_pier(ra, 20.0) == 1);

    const int passthrough_before = st->command_count('P');
    alpacacore::test::require_alpaca_error([&] { driver->slew_to_coordinates_async(ra, 20.0); },
                                           alpacacore::AlpacaError::InvalidOperation);
    CHECK_FALSE(driver->get_slewing());
    CHECK(st->goto_count.load() == 0);
    CHECK(st->command_count('P') == passthrough_before);
    driver->set_connected(false);
}

TEST_CASE("Celestron NexStar starts CGX and CGX-L with their measured RA slew leads",
          "[celestron][telescope][async][ra-offset]") {
    const auto [model, expected_lead] =
        GENERATE(std::make_pair(23, 25.0), std::make_pair(24, 27.0), std::make_pair(9, 0.0));
    alpacacore::test::FakeTaskClock clock;
    auto st = std::make_shared<FakeCelestronState>();
    st->clock = &clock;
    st->model_id = static_cast<unsigned char>(model);
    alpacacore::test::FakeMountServer server(celestron_responder(st));
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    const double ra = no_flip_ra_hours();
    driver->slew_to_coordinates_async(ra, 25.0);
    REQUIRE(wait_until([&] { return st->goto_count.load() == 1; }, 3000));
    const auto raw_ra = std::stoul(st->position().substr(0, 6), nullptr, 16);
    const double wire_ra = static_cast<double>(raw_ra) * 24.0 / 16777216.0;
    CHECK(std::remainder(wire_ra - ra, 24.0) * 54000.0 == Catch::Approx(expected_lead).margin(0.1));
    driver->set_connected(false);
}

TEST_CASE("Celestron NexStar CGX and CGX-L refuse cross-pier Park before starting its worker",
          "[celestron][telescope][park][goto-safety]") {
    const unsigned char model = GENERATE(23, 24);
    alpacacore::test::FakeTaskClock clock;
    auto st = std::make_shared<FakeCelestronState>();
    st->clock = &clock;
    st->model_id = model;
    const double target_ra = std::fmod(no_flip_ra_hours() + 4.0, 24.0);
    constexpr double kWireTurn = 16777216.0;
    std::array<char, 32> target_position{};
    std::snprintf(target_position.data(), target_position.size(), "%06X00,%06X00#",
                  static_cast<unsigned>(target_ra * kWireTurn / 24.0), static_cast<unsigned>(85.0 * kWireTurn / 360.0));
    const auto respond = celestron_responder(st);
    alpacacore::test::FakeMountServer server([&](const std::string& command) {
        if (command == "e") return std::string(target_position.data());
        return respond(command);
    });
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    driver->set_site_latitude(40.0);
    driver->set_park();
    REQUIRE(driver->get_destination_side_of_pier(target_ra, 85.0) == 1);
    alpacacore::test::require_alpaca_error([&] { driver->park(); }, alpacacore::AlpacaError::InvalidOperation);
    CHECK_FALSE(driver->get_slewing());
    CHECK_FALSE(driver->get_at_park());
    CHECK(st->goto_count.load() == 0);
    driver->set_connected(false);
}
