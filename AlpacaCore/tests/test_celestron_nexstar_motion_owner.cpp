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
//
// Motion-owner follow-ups (issue #2467): tests that pin the #2263 motion-claim table for this driver.

#include <alpacacore/telescope_driver.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/motion_guards.h>
#include <alpacacore/vendor/celestron/celestron_protocol_wrapper.h>
#include <alpacacore/vendor/celestron/celestron_telescope_driver.h>

#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <future>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <system_error>
#include <thread>
#include <vector>

#include "catch2_compat.h"
#include "concurrency_stress.h"
#include "driver_rig.h"
#include "fake_celestron_handset.h"
#include "fake_mount_server.h"
#include "fake_task_clock.h"

namespace {

namespace cel = alpacacore::vendor::celestron;
using alpacacore::test::CelestronTracking;
using alpacacore::test::FakeCelestronHandset;
using alpacacore::test::require_alpaca_error;
using alpacacore::test::wait_until;
using namespace std::chrono_literals;

// The driver on a caller-owned task clock over a fake handset: tracking on, the mount at 12AB0500,20000500, and the
// model and pier bytes of an Alt-Az HC (a GEM's 'W' would send a slew through the meridian-flip path half the day).
struct NexstarRig {
    alpacacore::test::FakeTaskClock clock;
    std::shared_ptr<FakeCelestronHandset> st;
    std::atomic<alpacacore::test::Latch*> hold_next_guide{nullptr};     // keeps the next pulse chunk on the wire
    std::atomic<alpacacore::test::Latch*> hold_next_cancel{nullptr};    // keeps the next GOTO cancel on the wire
    std::atomic<alpacacore::test::Latch*> hold_dec_home{nullptr};       // keeps the next home start of Dec on the wire
    std::atomic<alpacacore::test::Latch*> hold_after_loss{nullptr};     // keeps the cancel after a lost one on the wire
    std::atomic<alpacacore::test::Latch*> hold_next_tracking{nullptr};  // keeps the next tracking write on the wire
    std::atomic<alpacacore::test::Latch*> hold_next_goto_read{nullptr};  // keeps the next L query on the wire
    std::atomic<int> next_stop_reply_delay_ms{0};                       // real time before the next rate 0 is answered
    std::atomic<bool> dec_stop_received{false};                         // answered or not
    std::atomic<int> lose_cancels{0};                                   // this many cancels never reach the mount
    std::atomic<int> lose_rate_stops{0};                                // the same for the rate 0 of an axis
    std::atomic<int> done_axis{-1};                                     // this motor says that its GOTO is done
    enum class Moves : std::uint8_t { Nothing, Rate, Goto };            // Goto: a GOTO or a home search
    std::array<std::atomic<Moves>, 2> axis{};  // what each motor does, from the answered frames
    std::unique_ptr<alpacacore::test::FakeMountServer> server;
    std::unique_ptr<alpacacore::TelescopeDriver> driver;

    explicit NexstarRig(int response_timeout_ms = 6000, char model = '0', bool hand_controller = true) {
        st = std::make_shared<FakeCelestronHandset>(clock, CelestronTracking::EqNorth, "12AB0500,20000500#");
        if (!hand_controller) st->firmware_major = st->firmware_minor = 0;
        st->model_id.store(model);
        st->pier_side.store('0');
        server = std::make_unique<alpacacore::test::FakeMountServer>(
            [this, answer = st->responder()](const std::string& command) {
                if (command.size() >= 4 && command[0] == 'P' && command[3] == 0x26) {
                    if (auto* latch = hold_next_guide.exchange(nullptr)) latch->block();
                }
                if (command.size() >= 4 && command[0] == 'P' && command[2] == 0x11 && command[3] == 0x0B) {
                    if (auto* latch = hold_dec_home.exchange(nullptr)) latch->block();
                }
                if (command.size() >= 4 && command[0] == 'P' && command[3] == 0x13 && command[2] - 0x10 == done_axis) {
                    return std::string("\xFF#");
                }
                if (!command.empty() && command[0] == 'M') {
                    if (auto* latch = hold_next_cancel.exchange(nullptr)) latch->block();
                    if (lose_cancels > 0) {
                        --lose_cancels;
                        hold_next_cancel = hold_after_loss.exchange(nullptr);
                        return std::string();
                    }
                }
                if (lose_rate_stops > 0 && command.size() >= 6 && command[0] == 'P' && command[4] == 0 &&
                    command[5] == 0 && (command[3] == 6 || command[3] == 7 || command[3] == 36 || command[3] == 37)) {
                    --lose_rate_stops;
                    return std::string();
                }
                if (command == "L") {
                    if (auto* latch = hold_next_goto_read.exchange(nullptr)) latch->block();
                }
                if (!command.empty() && command[0] == 'T') {
                    if (auto* latch = hold_next_tracking.exchange(nullptr)) latch->block();
                }
                if (command.size() >= 6 && command[0] == 'P' && command[4] == 0 && command[5] == 0) {
                    const int delay = next_stop_reply_delay_ms.exchange(0);
                    std::this_thread::sleep_for(std::chrono::milliseconds(delay));  // wire latency
                }
                // Stops that wait for no answer can arrive in one read.
                if (command.find(std::string{'P', 3, 0x11, 6, 0, 0, 0, 0}) != std::string::npos) {
                    dec_stop_received = true;
                }
                std::string reply = answer(command);
                if (!reply.empty()) note_answered(command);
                return reply;
            });
        REQUIRE(server->ok());
        cel::ConnectionInfo info;
        info.type = cel::ConnectionType::Network;
        info.host = "127.0.0.1";
        info.tcp_port = server->port();
        info.response_timeout_ms = response_timeout_ms;
        driver = cel::create_celestron_telescope_with_site(0, info, std::nullopt, std::nullopt, std::nullopt,
                                                           std::nullopt, cel::CelestronAlignmentSetting::Auto, clock);
        REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
        cel::set_status_poll_paused_for_testing(*driver, true);  // the poll sends nothing of its own
    }
    ~NexstarRig() { CHECK_NOTHROW(driver->set_connected(false)); }

    bool moving(Moves how) const { return axis[0] == how || axis[1] == how; }

private:
    // A GOTO of the hand controller takes both axes. Every frame to a motor takes the axis of that motor only.
    void note_answered(const std::string& command) {
        if (command[0] == 'r' || command[0] == 'R') {
            axis[0] = axis[1] = Moves::Goto;
        } else if (command[0] == 'M') {
            for (auto& motor : axis) {
                if (motor == Moves::Goto) motor = Moves::Nothing;
            }
        } else if (command.size() >= 6 && command[0] == 'P' && (command[2] == 0x10 || command[2] == 0x11)) {
            auto& motor = axis[command[2] - 0x10];
            const int op = command[3];
            if (op == 0x0B || op == 0x02 || op == 0x17) motor = Moves::Goto;
            if (op == 6 || op == 7 || op == 36 || op == 37) {
                motor = command[4] == 0 && command[5] == 0 ? Moves::Nothing : Moves::Rate;
            }
        }
    }
};

// Steps the fake clock `span` in 250 ms steps, each settled.
void step_virtual(alpacacore::test::FakeTaskClock& clock, std::chrono::milliseconds span) {
    for (auto done = std::chrono::milliseconds(0); done < span; done += std::chrono::milliseconds(250)) {
        clock.advance(std::chrono::milliseconds(250));
        clock.wait_for_woken_settled(std::chrono::seconds(2));
    }
}

bool advance_until(alpacacore::test::FakeTaskClock& clock, const std::function<bool()>& pred) {
    return alpacacore::test::step_until(clock, pred, {.rendezvous = std::chrono::seconds(5)});
}

// Rate-0 frames sent to the RA (axis 0) or DEC (axis 1) motor.
int zero_rate_stops(FakeCelestronHandset& st, int axis) {
    const auto device = static_cast<unsigned char>(axis == 0 ? 0x10 : 0x11);
    std::lock_guard<std::mutex> lock(st.command_mutex);
    int n = 0;
    for (const auto& c : st.commands) {
        if (c.size() < 6 || c[0] != 'P' || static_cast<unsigned char>(c[2]) != device) continue;
        const auto op = static_cast<unsigned char>(c[3]);
        if ((op == 6 || op == 7 || op == 36 || op == 37) && c[4] == '\0' && c[5] == '\0') ++n;
    }
    return n;
}

}  // namespace

// PIN: ends the overlap refusal for a completed Park. Mutation that breaks it: drop the motion_owner_.finished() call
// in set_slewing_flag_locked() (celestron_telescope_driver.cpp, the Slewing-false branch), so the refusal never ends.
// A Park that has completed ends the overlap refusal: the PulseGuide is then refused only for the parked mount
// (InvalidWhileParked, no longer the slew text), and accepted again after Unpark.
TEST_CASE("Celestron motion owner - PulseGuide is accepted again after a Park completes and Unpark runs (#2467)",
          "[celestron][telescope][pulseguide][motion-owner]") {
    NexstarRig rig(6000, static_cast<char>(7));  // an SLT: Unpark's tracking restore needs a known mount model
    REQUIRE(rig.driver->get_can_pulse_guide());
    REQUIRE(rig.clock.wait_for_waiters(1, std::chrono::seconds(5)));
    rig.driver->park();
    std::string running_text;
    CHECK(alpacacore::test::error_code_of([&] { rig.driver->pulse_guide(2, 100); }, &running_text) ==
          alpacacore::AlpacaError::InvalidWhileParked);  // a Park keeps its older refusal
    REQUIRE(advance_until(rig.clock, [&] { return alpacacore::test::park_done(*rig.driver); }));
    REQUIRE(rig.driver->get_at_park());
    std::string parked_text;
    CHECK(alpacacore::test::error_code_of([&] { rig.driver->pulse_guide(2, 100); }, &parked_text) ==
          alpacacore::AlpacaError::InvalidWhileParked);
    CHECK(parked_text.find("slew, park or home is running") == std::string::npos);
    CHECK(rig.st->guide_command_count(0) == 0);

    rig.driver->unpark();
    REQUIRE(advance_until(rig.clock, [&] { return !rig.driver->get_at_park() && !rig.driver->get_slewing(); }));
    rig.driver->set_tracking(true);
    CHECK_NOTHROW(rig.driver->pulse_guide(2, 100));
    CHECK(rig.st->guide_command_count(0) == 1);
    CHECK(rig.driver->get_is_pulse_guiding());
}

// PIN: a refused chain start stops the axis through the send gate: the stop is on the wire, the pulse state is closed,
// and the error reaches the client.
TEST_CASE("Celestron motion owner - a refused pulse chain start stops the axis and closes the pulse (#2467)",
          "[celestron][telescope][pulseguide][motion-owner]") {
    NexstarRig rig;
    REQUIRE(rig.driver->get_can_pulse_guide());
    cel::nexstar_seams_for_testing(*rig.driver).pulse_spawn.set([](std::function<void()>) -> std::thread {
        throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
    });
    const int stops = zero_rate_stops(*rig.st, 0);
    require_alpaca_error([&] { rig.driver->pulse_guide(3, 5000); }, alpacacore::AlpacaError::DriverException);
    CHECK(rig.st->guide_command_count(0) == 1);  // the first chunk went out
    CHECK(zero_rate_stops(*rig.st, 0) > stops);  // and the axis was stopped
    CHECK_FALSE(rig.driver->get_is_pulse_guiding());
}

// RED on the unmodified driver: the blocking slew reads the pier (the flip decision) before it claims the mount, so a
// read that fails leaves a running pulse on its axis, as the async slew's order always did.
TEST_CASE("Celestron motion owner - a blocking slew whose pier read fails leaves a running pulse alone (#2467)",
          "[celestron][telescope][pulseguide][motion-owner]") {
    NexstarRig rig(300);
    REQUIRE(rig.driver->get_can_pulse_guide());
    REQUIRE(rig.clock.wait_for_waiters(1, std::chrono::seconds(5)));
    const std::size_t idle = rig.clock.waiter_count();
    rig.driver->pulse_guide(3, 5000);  // RA: no pier read of its own
    REQUIRE(rig.clock.wait_for_waiters(idle + 1, std::chrono::seconds(5)));
    REQUIRE(rig.st->guide_command_count(0) == 1);
    // The flip decision's pier read outlasts the 300 ms response timeout and its 200 ms read slice, by less than the
    // echo check of the next chunk waits (#3710).
    rig.st->pier_hold_ms.store(600);
    bool threw = false;
    try {
        rig.driver->slew_to_coordinates(5.5, 20.0);
    } catch (const alpacacore::AlpacaException&) {
        threw = true;
    }
    rig.st->pier_hold_ms.store(0);
    CHECK(threw);
    CHECK(rig.st->goto_count.load() == 0);
    CHECK(rig.driver->get_is_pulse_guiding());  // the pulse was not superseded
    step_virtual(rig.clock, std::chrono::milliseconds(3000));
    REQUIRE(wait_until([&] { return rig.st->guide_command_count(0) == 2; }, 5s));  // its next chunk still goes out
}

// PIN: a pulse chunk goes out only while its pulse still owns the axis. Mutation that breaks it: pulse_owns_locked()
// returning connected_ alone (celestron_telescope_driver.cpp), so the chain sends its stale chunk into the newer
// command's motion. The chunk hook lands the newer command on the chain's thread after the wait for the first chunk
// and before the second chunk takes mutex_: a newer PulseGuide on the same axis, a moving MoveAxis on it, or a slew.
TEST_CASE("Celestron motion owner - a pulse chunk is not sent once a newer command owns its axis (#2467)",
          "[celestron][telescope][pulseguiding][motion-owner]") {
    const int leg = GENERATE(0, 1, 2);
    CAPTURE(leg);
    // Declared before the rig: the chain thread and the hook use them until the rig's disconnect joins it.
    std::atomic<int> hook_calls{0};
    std::atomic<int> newer_code{-2};
    std::atomic<bool> chain_done{false};
    NexstarRig rig;
    REQUIRE(rig.driver->get_can_pulse_guide());
    // Non-zero rate frames (variable or fixed rate, either sign) sent to the RA motor: a moving MoveAxis on axis 0.
    const auto ra_rate_moves = [&rig] {
        std::lock_guard<std::mutex> lock(rig.st->command_mutex);
        int n = 0;
        for (const auto& c : rig.st->commands) {
            if (c.size() < 6 || c[0] != 'P' || static_cast<unsigned char>(c[2]) != 0x10) continue;
            const auto op = static_cast<unsigned char>(c[3]);
            if ((op == 6 || op == 7 || op == 36 || op == 37) && (c[4] != '\0' || c[5] != '\0')) ++n;
        }
        return n;
    };
    cel::nexstar_seams_for_testing(*rig.driver).pulse_spawn.set([&chain_done](std::function<void()> body) {
        return std::thread([body = std::move(body), &chain_done] {
            body();
            chain_done.store(true);  // the chain made its chunk decision and returned
        });
    });
    cel::nexstar_seams_for_testing(*rig.driver).pulse_chunk.set([&] {
        if (hook_calls.fetch_add(1) != 0) return;
        newer_code.store(alpacacore::test::worker_code_of([&] {
            if (leg == 0) {
                rig.driver->pulse_guide(3, 1000);  // one chunk: no chain of its own, so no start() on this slot
            } else if (leg == 1) {
                rig.driver->move_axis(0, 0.5);
            } else {
                rig.driver->slew_to_coordinates_async(5.5, 20.0);
            }
        }));
    });
    REQUIRE(rig.clock.wait_for_waiters(1, std::chrono::seconds(5)));
    const std::size_t idle = rig.clock.waiter_count();
    const int moves_before = ra_rate_moves();
    rig.driver->pulse_guide(3, 5000);  // RA, 500 cs: a 255 cs first chunk and a 245 cs second one from the chain
    REQUIRE(rig.clock.wait_for_waiters(idle + 1, std::chrono::seconds(5)));
    REQUIRE(rig.st->guide_command_count(0) == 1);
    // Step the chain through its 2550 ms wait, and no further once the hook has run.
    for (int i = 0; i < 20 && hook_calls.load() == 0; ++i) {
        rig.clock.advance(std::chrono::milliseconds(250));
        rig.clock.wait_for_woken_settled(std::chrono::seconds(2));
    }
    REQUIRE(hook_calls.load() == 1);
    // Real time: the chain thread runs the newer command's exchanges with the fake handset, then decides its chunk.
    REQUIRE(wait_until([&] { return chain_done.load(); }, 5s));
    CHECK(newer_code.load() == 0);
    if (leg == 0) {
        CHECK(rig.st->guide_command_count(0) == 2);  // the first chunk and the newer pulse; no stale second chunk
    } else {
        CHECK(rig.st->guide_command_count(0) == 1);  // the first chunk only
    }
    if (leg == 1) {
        CHECK(ra_rate_moves() == moves_before + 1);  // the MoveAxis's own rate went out
    }
    if (leg == 2) {
        // Real time: the slew body sends its GOTO on its own thread.
        CHECK(wait_until([&] { return rig.st->goto_count.load() == 1; }, 5s));
    }
    CHECK(hook_calls.load() == 1);
}

// #3371: a Dec pulse chunk is on the wire when a second motion command comes: the command queues at the send gate, and
// goes out once the chunk was answered and only while it still owns its axis.
// Falsified by: celestron_telescope_driver.cpp send_motion_locked() dropping the send_cv_.wait(), (the RA pulse chunk
// is committed to the wire before the client's MoveAxis takes RA, and lands in front of the jog).
TEST_CASE("Celestron motion owner - a command behind a pulse chunk on the wire goes out only while it owns its axis",
          "[celestron][telescope][pulseguiding][motion-owner]") {
    alpacacore::test::Latch wire;
    std::atomic<int> queued{0};
    std::atomic<int> chains_done{0};
    NexstarRig rig;
    const alpacacore::test::ReleaseLatchOnExit release_wire{wire};
    REQUIRE(rig.driver->get_can_pulse_guide());
    cel::nexstar_seams_for_testing(*rig.driver).pulse_spawn.set([&chains_done](std::function<void()> body) {
        return std::thread([body = std::move(body), &chains_done] {
            body();
            ++chains_done;
        });
    });
    cel::nexstar_seams_for_testing(*rig.driver).send_queued.set([&queued] { ++queued; });
    REQUIRE(rig.clock.wait_for_waiters(1, 5s));
    const auto idle = rig.clock.waiter_count();
    const auto hold_second_dec_chunk = [&](std::chrono::milliseconds left) {
        rig.hold_next_guide = &wire;
        rig.clock.advance(left);
        REQUIRE(wire.wait_entered());
    };
    rig.driver->pulse_guide(0, 5000);  // Dec, 500 cs: a 255 cs first chunk, and a 245 cs second one from the chain
    REQUIRE(rig.clock.wait_for_waiters(idle + 1, 5s));

    SECTION("an RA pulse chunk whose axis a MoveAxis takes meanwhile") {
        step_virtual(rig.clock, 250ms);
        rig.driver->pulse_guide(3, 5000);
        REQUIRE(rig.clock.wait_for_waiters(idle + 2, 5s));
        hold_second_dec_chunk(2300ms);
        rig.clock.advance(250ms);
        REQUIRE(wait_until([&] { return queued == 1; }, 5s));
        auto jog = std::async(std::launch::async, [&] { rig.driver->move_axis(0, 0.5); });
        const bool both_queued = wait_until([&] { return queued == 2; }, 5s);
        wire.release();
        CHECK_NOTHROW(jog.get());
        CHECK(both_queued);
        REQUIRE(wait_until([&] { return chains_done == 2; }, 5s));
        CHECK(rig.st->guide_command_count(0) == 1);
    }
    SECTION("an RA PulseGuide") {
        hold_second_dec_chunk(2550ms);
        auto pulse = std::async(std::launch::async, [&] { rig.driver->pulse_guide(3, 1000); });
        const bool pulse_queued = wait_until([&] { return queued == 1; }, 5s);
        wire.release();
        CHECK_NOTHROW(pulse.get());
        CHECK(pulse_queued);
        CHECK(rig.st->guide_command_count(0) == 1);
    }
    SECTION("a FindHome") {
        rig.st->hold_home = true;
        hold_second_dec_chunk(2550ms);
        auto home = std::async(std::launch::async, [&] { rig.driver->find_home(); });
        const bool home_queued = wait_until([&] { return queued == 1; }, 5s);
        wire.release();
        CHECK_NOTHROW(home.get());
        CHECK(home_queued);
        CHECK(rig.st->level_start_count == 2);
        CHECK(rig.driver->get_slewing());
    }
    CHECK(rig.st->guide_command_count(1) == 2);
    cel::nexstar_seams_for_testing(*rig.driver).send_queued.set({});
}

TEST_CASE("Celestron motion owner - a failed pulse rearm sends no later guide chunk and logs the reason once",
          "[celestron][telescope][pulseguiding][motion-owner]") {
    const bool standard_error = GENERATE(false, true);
    std::atomic<int> warnings{0};
    const std::string expected =
        standard_error ? "Pulse-guide chunk chain aborted: failed rearm" : "Pulse-guide chunk chain aborted";
    alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Warn, [&](auto, std::string_view message) {
        if (message == expected) ++warnings;
    });
    NexstarRig rig;
    cel::nexstar_seams_for_testing(*rig.driver).pulse_chunk.set([standard_error] {
        if (standard_error) throw std::runtime_error("failed rearm");
        throw 1;
    });
    REQUIRE(rig.clock.wait_for_waiters(1, 5s));
    const auto idle = rig.clock.waiter_count();
    rig.driver->pulse_guide(3, 7000);
    REQUIRE(rig.clock.wait_for_waiters(idle + 1, 5s));
    REQUIRE(rig.st->guide_command_count(0) == 1);
    step_virtual(rig.clock, 2750ms);
    REQUIRE(wait_until([&] { return warnings.load() == 1; }, 5s));
    step_virtual(rig.clock, 8s);
    CHECK(rig.st->guide_command_count(0) == 1);
    CHECK(warnings.load() == 1);
    // #3907: the pulse failed, so it never reads as completed.
    alpacacore::test::require_alpaca_error([&] { (void)rig.driver->get_is_pulse_guiding(); },
                                           alpacacore::AlpacaError::DriverException);
}

// #3907: a chunk that fails after a newer command took its axis is not a failure the client has to see.
TEST_CASE("Celestron motion owner - a failed chunk of a pulse a MoveAxis ended keeps no error",
          "[celestron][telescope][pulseguiding][motion-owner]") {
    std::atomic<bool> chain_done{false};
    NexstarRig rig;
    cel::nexstar_seams_for_testing(*rig.driver).pulse_spawn.set([&chain_done](std::function<void()> body) {
        return std::thread([body = std::move(body), &chain_done] {
            body();
            chain_done.store(true);
        });
    });
    cel::nexstar_seams_for_testing(*rig.driver).pulse_chunk.set([&] {
        rig.driver->move_axis(0, 1.0);  // takes RA, and wakes this body without joining it
        throw std::runtime_error("failed rearm");
    });
    REQUIRE(rig.clock.wait_for_waiters(1, 5s));
    const auto idle = rig.clock.waiter_count();
    rig.driver->pulse_guide(3, 5000);
    REQUIRE(rig.clock.wait_for_waiters(idle + 1, 5s));
    step_virtual(rig.clock, 2750ms);
    REQUIRE(wait_until([&] { return chain_done.load(); }, 5s));
    CHECK_FALSE(rig.driver->get_is_pulse_guiding());
}

// #3306: MoveAxis on one axis takes the slew claim, but the GOTO or FindHome still drives the other axis.
TEST_CASE(
    "Celestron motion owner - after a jog, a pulse on the axis the GOTO or FindHome still drives is refused (#3306)",
    "[celestron][telescope][pulseguide][motion-owner][goto-safety]") {
    const bool home = GENERATE(false, true);
    CAPTURE(home);
    NexstarRig rig;
    REQUIRE(rig.driver->get_can_pulse_guide());
    rig.st->hold_home.store(home);
    rig.st->goto_never_ends.store(!home);
    if (home) {
        rig.driver->find_home();
    } else {
        rig.driver->slew_to_coordinates_async(5.5, 20.0);
        REQUIRE(wait_until([&] { return rig.st->goto_count.load() == 1; }, 5s));
    }
    rig.driver->move_axis(0, 0.5);
    CHECK(alpacacore::test::error_code_of([&] { rig.driver->pulse_guide(0, 500); }) ==
          alpacacore::AlpacaError::InvalidOperation);
    CHECK(rig.st->guide_command_count(1) == 0);
    // Ending the jog must not leave the other axis moving with nothing owning it.
    const int dec_stops = zero_rate_stops(*rig.st, 1);
    rig.driver->move_axis(0, 0.0);
    CHECK(zero_rate_stops(*rig.st, 1) > dec_stops);
    rig.driver->abort_slew();
}

// #3306: the refusal lasts only while the GOTO or FindHome drives that axis. Once that axis's motor reports its motion
// done (MC_SLEW_DONE, MC_LEVEL_DONE), a pulse there is accepted beside the jog (#2503).
TEST_CASE(
    "Celestron motion owner - after a jog, a pulse is accepted once the GOTO or FindHome on the other axis is "
    "done (#3306)",
    "[celestron][telescope][pulseguide][motion-owner][goto-safety]") {
    const bool home = GENERATE(false, true);
    CAPTURE(home);
    NexstarRig rig;
    rig.st->hold_home.store(home);
    rig.st->goto_never_ends.store(!home);
    if (home) {
        rig.driver->find_home();
    } else {
        rig.driver->slew_to_coordinates_async(5.5, 20.0);
        REQUIRE(wait_until([&] { return rig.st->goto_count.load() == 1; }, 5s));
    }
    rig.driver->move_axis(0, 0.5);
    REQUIRE(alpacacore::test::error_code_of([&] { rig.driver->pulse_guide(0, 500); }) ==
            alpacacore::AlpacaError::InvalidOperation);
    // A status read with a bad reply is not "done": the refusal holds until a read says so.
    rig.st->invalid_home_status.store(home);
    rig.st->invalid_mc_slew_status.store(!home);
    (void)cel::poll_status_now_for_testing(*rig.driver);
    CHECK(alpacacore::test::error_code_of([&] { rig.driver->pulse_guide(0, 500); }) ==
          alpacacore::AlpacaError::InvalidOperation);
    rig.st->invalid_home_status.store(false);
    rig.st->invalid_mc_slew_status.store(false);
    rig.st->hold_home.store(false);
    rig.st->goto_never_ends.store(false);
    step_virtual(rig.clock, 3s);                             // past the fake GOTO's 1.5 s
    REQUIRE(cel::poll_status_now_for_testing(*rig.driver));  // one poll tick asks the Dec motor
    CHECK_NOTHROW(rig.driver->pulse_guide(0, 500));
    CHECK(rig.st->guide_command_count(1) == 1);
    CHECK(rig.driver->get_slewing());  // the jog runs on
    rig.driver->abort_slew();
}

// #3306: the MoveAxis cap of a jog that took one axis from a GOTO stops both axes, as a MoveAxis stop then does: a stop
// of the jog's axis alone would leave the GOTO driving the other with nothing owning it.
// A cap that cannot start stops both axes the same way.
TEST_CASE("Celestron motion owner - the cap of a jog that took one axis from a GOTO stops both axes (#3306)",
          "[celestron][telescope][motion-owner][goto-safety][motion-limits]") {
    const bool refused = GENERATE(false, true);
    CAPTURE(refused);
    std::thread::id cap_thread;  // before the rig: the stored spawn seam refers to it until the rig dies
    NexstarRig rig;
    if (refused) {
        cel::nexstar_seams_for_testing(*rig.driver).move_axis_cap_spawn.set([](std::function<void()>) -> std::thread {
            throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
        });
    } else {
        rig.driver->set_move_axis_time_limit(2s);
        // The cap body starts late, as on a loaded runner: a real-time scheduling delay, which the stepping below must
        // wait out (the CI flake of 2026-12-11 stepped past the cap's deadline before its body first waited).
        cel::nexstar_seams_for_testing(*rig.driver).move_axis_cap_spawn.set([&cap_thread](std::function<void()> body) {
            std::thread thread([body = std::move(body)] {
                std::this_thread::sleep_for(200ms);
                body();
            });
            cap_thread = thread.get_id();
            return thread;
        });
    }
    rig.st->goto_never_ends.store(true);
    rig.driver->slew_to_coordinates_async(5.5, 20.0);
    REQUIRE(wait_until([&] { return rig.st->goto_count.load() == 1; }, 5s));
    const int cancels = rig.st->cancel_goto_count.load();
    const int dec_stops = zero_rate_stops(*rig.st, 1);
    if (refused) {
        CHECK(alpacacore::test::error_code_of([&] { rig.driver->move_axis(0, 0.5); }) ==
              alpacacore::AlpacaError::DriverException);
    } else {
        rig.driver->move_axis(0, 0.5);
        // step_virtual settles only the threads it wakes, so a body that has not reached its clock wait yet would
        // see the steps go by; step only once it is parked there.
        REQUIRE(rig.clock.wait_for_waiter_thread(cap_thread, 5s));
    }
    cel::set_status_poll_paused_for_testing(*rig.driver, false);
    step_virtual(rig.clock, 6s);  // the cap at 2 s, its verified stop after it
    CHECK(rig.st->cancel_goto_count.load() > cancels);
    CHECK(zero_rate_stops(*rig.st, 1) > dec_stops);
    rig.driver->abort_slew();
}

namespace {

using Command = std::function<void(alpacacore::TelescopeDriver&)>;
const Command kPark = [](alpacacore::TelescopeDriver& d) { d.park(); };
const Command kSlewAsync = [](alpacacore::TelescopeDriver& d) { d.slew_to_coordinates_async(5.5, 20.0); };
const Command kSlew = [](alpacacore::TelescopeDriver& d) { d.slew_to_coordinates(5.5, 20.0); };
const Command kFindHome = [](alpacacore::TelescopeDriver& d) { d.find_home(); };

constexpr char kKnownModel = 7;  // an SLT: Unpark needs a model it knows

// Jogs `axis` under a cap of 2 s and returns the thread of the cap body once it waits on the task clock.
std::thread::id jog_capped(NexstarRig& rig, int axis) {
    std::promise<std::thread::id> started;
    auto& seam = cel::nexstar_seams_for_testing(*rig.driver).move_axis_cap_spawn;
    seam.set([&started](std::function<void()> body) {
        std::thread thread(std::move(body));
        started.set_value(thread.get_id());
        return thread;
    });
    rig.driver->set_move_axis_time_limit(2s);
    rig.driver->move_axis(axis, 0.5);
    seam.set([](std::function<void()> body) { return std::thread(std::move(body)); });
    const auto cap = started.get_future().get();
    REQUIRE(rig.clock.wait_for_waiter_thread(cap, 5s));
    return cap;
}

// Text that Slewing raises, or empty.
std::string slewing_error(alpacacore::TelescopeDriver& driver) {
    std::string text;
    alpacacore::test::error_code_of([&] { (void)driver.get_slewing(); }, &text);
    return text;
}

// The driver still takes Dec as moved by a MoveAxis: a Disconnect sends the stop of such an axis only.
void require_disconnect_stops_dec(NexstarRig& rig) {
    const int stops = zero_rate_stops(*rig.st, 1);
    rig.driver->set_connected(false);
    CHECK(zero_rate_stops(*rig.st, 1) > stops);
}

}  // namespace

// #4014: a command that replaces a jog stops it itself, because its GOTO or home search can be refused or lost.
TEST_CASE("Celestron motion owner - a slew, Park or FindHome stops the running MoveAxis before its own command (#4014)",
          "[celestron][telescope][motion-owner][goto-safety][motion-limits]") {
    const auto& [name, command] = GENERATE(
        table<const char*, Command>({{"Park", kPark}, {"async", kSlewAsync}, {"sync", kSlew}, {"home", kFindHome}}));
    CAPTURE(name);
    NexstarRig rig(6000, kKnownModel);
    jog_capped(rig, 1);
    const int stops = zero_rate_stops(*rig.st, 1);
    alpacacore::test::call_stepping(rig.clock, [&] { command(*rig.driver); });
    REQUIRE(wait_until([&] { return rig.st->goto_count.load() + rig.st->level_start_count.load() > 0; }, 5s));
    const int sent = zero_rate_stops(*rig.st, 1);
    CHECK(sent > stops);
    REQUIRE(rig.st->cancel_goto_count.load() == 1);
    if (rig.st->goto_count.load() > 0) CHECK(rig.st->cancel_first_seq.load() < rig.st->goto_last_seq.load());
    // The jog and its cap ended with that stop: nothing holds Slewing, and nothing stops the axis again.
    cel::set_status_poll_paused_for_testing(*rig.driver, false);
    CHECK(advance_until(rig.clock, [&] { return !rig.driver->get_slewing(); }));
    step_virtual(rig.clock, 3s);
    CHECK(zero_rate_stops(*rig.st, 1) == sent);
    CHECK_FALSE(rig.driver->get_slewing());
}

// A jog runs until the stop in front of the GOTO, and so does its cap. The cap ends the jog only, not the operation.
TEST_CASE("Celestron motion owner - the cap of a jog that a waiting slew or Park replaces ends the jog only (#4014)",
          "[celestron][telescope][motion-owner][goto-safety][motion-limits]") {
    const bool park = GENERATE(false, true);
    CAPTURE(park);
    alpacacore::test::Latch body;
    NexstarRig rig(6000, kKnownModel);
    const alpacacore::test::ReleaseLatchOnExit release_body{body};
    const auto cap = jog_capped(rig, 1);
    const int stops = zero_rate_stops(*rig.st, 1);
    std::atomic<bool> cap_reported{false};
    const alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Info, [&](auto, std::string_view message) {
        if (message.find("the driver stopped it") != std::string_view::npos) cap_reported = true;
    });
    cel::nexstar_seams_for_testing(*rig.driver).slew_spawn.set(alpacacore::test::spawn_held_by(body));
    (park ? kPark : kSlewAsync)(*rig.driver);
    REQUIRE(body.wait_entered());
    REQUIRE(alpacacore::test::step_until(rig.clock, [&] { return cap_reported.load(); }, {.on_thread = cap}));
    CHECK(zero_rate_stops(*rig.st, 1) > stops);
    CHECK(rig.driver->get_slewing());  // throws for a stored error
    body.release();
    REQUIRE(wait_until([&] { return rig.st->goto_count.load() == 1; }, 5s));
    REQUIRE(advance_until(rig.clock, [&] { return !rig.driver->get_slewing(); }));
    CHECK(rig.driver->get_at_park() == park);
}

TEST_CASE("Celestron motion owner - a command that cannot stop the running MoveAxis is not sent (#4014)",
          "[celestron][telescope][motion-owner][goto-safety][motion-limits]") {
    const auto& [name, command] = GENERATE(
        table<const char*, Command>({{"Park", kPark}, {"async", kSlewAsync}, {"sync", kSlew}, {"home", kFindHome}}));
    CAPTURE(name);
    NexstarRig rig(300, kKnownModel);
    // Stepped only once the call waits on the clock, which a blocking slew does after its GOTO.
    const auto run = [&](const Command& start) {
        alpacacore::test::call_stepping(rig.clock, [&] { start(*rig.driver); });
    };
    SECTION("the stop of the failure works and ends the jog with its cap") {
        jog_capped(rig, 1);
        const int running = zero_rate_stops(*rig.st, 1);
        rig.lose_cancels = 1;
        std::string error;  // from the call, or from Slewing for an async command
        alpacacore::test::error_code_of([&] { run(command); }, &error);
        if (error.empty()) {
            REQUIRE(wait_until([&] { return !(error = slewing_error(*rig.driver)).empty(); }, 10s));
        }
        // Two stops of two frames each: the one whose cancel was lost, and that of the failure, which follows the text.
        const int stops = running + 4;
        REQUIRE(wait_until([&] { return zero_rate_stops(*rig.st, 1) == stops; }, 10s));
        CHECK(rig.st->cancel_goto_count.load() == 1);
        CHECK(error.find("the running MoveAxis could not be stopped") != std::string::npos);
        CHECK(error.find("may still be moving") == std::string::npos);
        step_virtual(rig.clock, 6s);
        CHECK(zero_rate_stops(*rig.st, 1) == stops);
        CHECK_NOTHROW(rig.driver->pulse_guide(0, 100));  // refused on an axis that a MoveAxis moves
    }
    SECTION("no stop works, so the jog keeps its flag") {
        jog_capped(rig, 1);
        rig.lose_cancels = 1000;
        alpacacore::test::error_code_of([&] { run(command); });
        REQUIRE(wait_until([&] { return slewing_error(*rig.driver).find("may still be moving") != std::string::npos; },
                           10s));
        require_disconnect_stops_dec(rig);
    }
    CHECK(rig.st->goto_requests.load() == 0);
    CHECK(rig.st->level_start_count.load() == 0);
}

TEST_CASE("Celestron motion owner - Unpark before the Park's GOTO ends the MoveAxis that the Park replaces (#4014)",
          "[celestron][telescope][motion-owner][goto-safety][motion-limits]") {
    alpacacore::test::Latch body;
    NexstarRig rig(6000, kKnownModel);
    const alpacacore::test::ReleaseLatchOnExit release_body{body};
    jog_capped(rig, 1);
    cel::nexstar_seams_for_testing(*rig.driver).slew_spawn.set(alpacacore::test::spawn_held_by(body));
    rig.driver->park();
    REQUIRE(body.wait_entered());
    alpacacore::test::call_stepping(rig.clock, [&] { rig.driver->unpark(); });
    // Its stop is verified on the task clock, while the held Park body stays off it.
    step_virtual(rig.clock, 1500ms);
    CHECK_FALSE(rig.driver->get_slewing());
    const int stops = zero_rate_stops(*rig.st, 1);
    step_virtual(rig.clock, 4s);
    CHECK(zero_rate_stops(*rig.st, 1) == stops);
    CHECK_FALSE(rig.driver->get_slewing());
}

TEST_CASE("Celestron motion owner - a refused start over a waiting slew ends the MoveAxis both replace (#4014)",
          "[celestron][telescope][motion-owner][goto-safety][motion-limits]") {
    const bool stops_lost = GENERATE(false, true);
    CAPTURE(stops_lost);
    alpacacore::test::Latch body;
    NexstarRig rig(300, kKnownModel);
    const alpacacore::test::ReleaseLatchOnExit release_body{body};
    jog_capped(rig, 1);
    auto& spawn = cel::nexstar_seams_for_testing(*rig.driver).slew_spawn;
    spawn.set(alpacacore::test::spawn_held_by(body));
    rig.driver->slew_to_coordinates_async(5.5, 20.0);
    REQUIRE(body.wait_entered());
    spawn.set([](std::function<void()>) -> std::thread {
        throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
    });
    if (stops_lost) rig.lose_cancels = 1000;
    require_alpaca_error([&] { rig.driver->park(); }, alpacacore::AlpacaError::DriverException);
    body.release();    // the Disconnect waits for it
    if (stops_lost) {  // the axis may still turn: the jog keeps its flag
        require_disconnect_stops_dec(rig);
    } else {
        CHECK_FALSE(rig.driver->get_slewing());
        CHECK_NOTHROW(rig.driver->pulse_guide(0, 100));
    }
}

// The waiting GOTO drives no axis yet, so the MoveAxis takes nothing over and the older jog keeps its own cap.
TEST_CASE(
    "Celestron motion owner - a MoveAxis over a waiting slew leaves the jog of the other axis its own cap (#4014)",
    "[celestron][telescope][motion-owner][goto-safety][motion-limits]") {
    alpacacore::test::Latch body;
    NexstarRig rig;
    const alpacacore::test::ReleaseLatchOnExit release_body{body};
    const auto cap = jog_capped(rig, 1);
    cel::nexstar_seams_for_testing(*rig.driver).slew_spawn.set(alpacacore::test::spawn_held_by(body));
    rig.driver->slew_to_coordinates_async(5.5, 20.0);
    REQUIRE(body.wait_entered());
    rig.driver->set_move_axis_time_limit(60s);
    rig.driver->move_axis(0, 0.5);
    const int ra_stops = zero_rate_stops(*rig.st, 0);
    const int dec_stops = zero_rate_stops(*rig.st, 1);
    CHECK(alpacacore::test::step_until(rig.clock, [&] { return zero_rate_stops(*rig.st, 1) > dec_stops; },
                                       {.on_thread = cap}));
    // The slew is gone, so nothing but Slewing tells the client why Dec stopped.
    CHECK(alpacacore::test::step_until(
        rig.clock,
        [&] {
            return slewing_error(*rig.driver).find("the longest allowed; the driver stopped it") != std::string::npos;
        },
        {.on_thread = cap}));
    step_virtual(rig.clock, 2s);
    CHECK(zero_rate_stops(*rig.st, 0) == ra_stops);
    CHECK(rig.st->goto_requests.load() == 0);
}

// A start that the slot refuses leaves no slew or Park that could report anything, so the cap reports as before.
TEST_CASE("Celestron motion owner - the cap of a jog reports its stop after a refused slew or Park (#4014)",
          "[celestron][telescope][motion-owner][goto-safety][motion-limits]") {
    const bool park = GENERATE(false, true);
    const bool stop_ignored = GENERATE(false, true);
    const bool abort_failed = GENERATE(false, true);  // it leaves Slewing true, and the refused start puts that back
    CAPTURE(park, stop_ignored, abort_failed);
    NexstarRig rig(300, kKnownModel);
    const auto cap = jog_capped(rig, 0);  // the handset moves RA only through a stop
    if (abort_failed) {
        rig.lose_cancels = 1;
        require_alpaca_error([&] { rig.driver->abort_slew(); }, alpacacore::AlpacaError::DriverException);
    }
    cel::nexstar_seams_for_testing(*rig.driver).slew_spawn.set([](std::function<void()>) -> std::thread {
        throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
    });
    require_alpaca_error([&] { (park ? kPark : kSlewAsync)(*rig.driver); }, alpacacore::AlpacaError::DriverException);
    CHECK(rig.driver->get_slewing());  // the jog runs on, and no error is stored
    rig.st->unsettled = stop_ignored;
    const std::string text = stop_ignored ? "the longest allowed; the stop failed" : "the driver stopped it";
    CHECK(alpacacore::test::step_until(
        rig.clock, [&] { return slewing_error(*rig.driver).find(text) != std::string::npos; }, {.on_thread = cap}));
    rig.st->unsettled = false;
}

// The stop in front of the GOTO is on the wire when the client starts a new jog on the same axis.
TEST_CASE("Celestron motion owner - the stop of a replaced MoveAxis does not end a newer one (#4014)",
          "[celestron][telescope][motion-owner][goto-safety][motion-limits]") {
    alpacacore::test::Latch cancel;
    NexstarRig rig;
    const alpacacore::test::ReleaseLatchOnExit release_cancel{cancel};
    jog_capped(rig, 1);
    cel::nexstar_seams_for_testing(*rig.driver).send_queued.set([&] { cancel.release(); });
    rig.hold_next_cancel = &cancel;
    rig.driver->slew_to_coordinates_async(5.5, 20.0);
    REQUIRE(cancel.wait_entered());
    rig.driver->move_axis(1, 0.25);  // claims the axis, then waits for the send gate
    cel::nexstar_seams_for_testing(*rig.driver).send_queued.set({});
    CHECK(rig.st->goto_requests.load() == 0);
    const int stops = zero_rate_stops(*rig.st, 1);
    CHECK(rig.driver->get_slewing());
    CHECK(advance_until(rig.clock, [&] { return zero_rate_stops(*rig.st, 1) > stops; }));  // its cap still runs
}

// Every order of three commands, and of four after a MoveAxis over a GOTO or home search, with the body of a slew or
// Park running or held before the send gate. What the driver keeps of the motions must agree with the motors after each
// command: a pulse is refused on an axis that moves, and once the client has stopped its MoveAxis, no axis moves. After
// an AbortSlew a pulse is accepted again.
TEST_CASE("Celestron motion owner - after any order of motion commands a stop leaves no axis moving (#4014)",
          "[celestron][telescope][pulseguide][motion-owner][goto-safety]") {
    enum class Step : std::uint8_t { StopRa, StopDec, JogRa, JogDec, Slew, HeldSlew, RefusedSlew, HeldPark, Home };
    enum class Spawn : std::uint8_t { Run, Hold, Refuse };
    constexpr std::array<const char*, 9> kNames{"stop RA",   "stop Dec",     "jog RA",    "jog Dec", "slew",
                                                "held slew", "refused slew", "held Park", "FindHome"};
    using Moves = NexstarRig::Moves;
    using Order = std::vector<Step>;
    const auto first =
        GENERATE(Order{Step::StopRa}, Order{Step::StopDec}, Order{Step::JogRa}, Order{Step::JogDec}, Order{Step::Slew},
                 Order{Step::HeldSlew}, Order{Step::RefusedSlew}, Order{Step::HeldPark}, Order{Step::Home},
                 Order{Step::Slew, Step::JogRa}, Order{Step::Slew, Step::JogDec}, Order{Step::Home, Step::JogRa},
                 Order{Step::Home, Step::JogDec});
    std::atomic<alpacacore::test::Latch*> body{nullptr};
    std::vector<std::unique_ptr<alpacacore::test::Latch>> bodies;  // a body can outlive its order
    std::atomic<Spawn> spawn{Spawn::Run};
    NexstarRig rig(6000, kKnownModel);
    rig.st->goto_never_ends = true;
    rig.st->hold_home = true;
    auto& driver = *rig.driver;
    cel::nexstar_seams_for_testing(driver).slew_spawn.set([&](std::function<void()> run) {
        if (spawn == Spawn::Refuse) {
            throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
        }
        return spawn == Spawn::Hold ? alpacacore::test::spawn_held_by(*body.load())(std::move(run))
                                    : std::thread(std::move(run));
    });
    const auto take = [&](Step step) {
        switch (step) {
            case Step::StopRa:
                return driver.move_axis(0, 0.0);
            case Step::StopDec:
                return driver.move_axis(1, 0.0);
            case Step::JogRa:
                return driver.move_axis(0, 0.5);
            case Step::JogDec:
                return driver.move_axis(1, 0.5);
            case Step::Slew:
            case Step::HeldSlew:
            case Step::RefusedSlew:
                return driver.slew_to_coordinates_async(5.5, 20.0);
            case Step::HeldPark:
                return driver.park();
            case Step::Home:
                return driver.find_home();
        }
    };
    for (int last = 0; last < 81; ++last) {
        std::string text;
        bool parking = false;
        bodies.push_back(std::make_unique<alpacacore::test::Latch>());
        const alpacacore::test::ReleaseLatchOnExit release_body{*bodies.back()};
        body = bodies.back().get();
        Order order = first;
        order.push_back(static_cast<Step>(last / 9));
        order.push_back(static_cast<Step>(last % 9));
        for (const Step step : order) {
            text += std::string(text.empty() ? "" : ", ") + kNames.at(static_cast<std::size_t>(step));
            CAPTURE(text);
            const bool held = step == Step::HeldSlew || step == Step::HeldPark;
            spawn = held ? Spawn::Hold : step == Step::RefusedSlew ? Spawn::Refuse : Spawn::Run;
            const int gotos = rig.st->goto_count;
            const int code = alpacacore::test::error_code_of([&] { take(step); });
            if (parking) {
                REQUIRE(code == (step == Step::HeldPark ? 0 : alpacacore::AlpacaError::InvalidWhileParked));
            } else {
                REQUIRE(code == (step == Step::RefusedSlew ? alpacacore::AlpacaError::DriverException : 0));
                parking = step == Step::HeldPark;
                if (step == Step::Slew) REQUIRE(wait_until([&] { return rig.st->goto_count > gotos; }, 5s));
            }
            cel::poll_status_now_for_testing(driver);  // it asks an axis that a GOTO still drives whether it is done
            for (const int axis : {0, 1}) {
                if (rig.axis[axis] == Moves::Nothing) continue;
                CAPTURE(axis);
                CHECK(driver.get_slewing());
                CHECK(alpacacore::test::error_code_of([&] { driver.pulse_guide(axis == 0 ? 2 : 0, 100); }) ==
                      (parking ? alpacacore::AlpacaError::InvalidWhileParked
                               : alpacacore::AlpacaError::InvalidOperation));
            }
        }
        CAPTURE(text);
        if (parking) {
            driver.abort_slew();
        } else if (!rig.moving(Moves::Rate)) {
            driver.move_axis(0, 0.0);
        } else {  // the client ends its own MoveAxis only
            const bool jogs[] = {rig.axis[0] == Moves::Rate, rig.axis[1] == Moves::Rate};
            for (const int axis : {0, 1}) {
                if (jogs[axis]) driver.move_axis(axis, 0.0);
            }
        }
        bodies.back()->release();  // a body that a newer command replaced sends nothing
        CHECK_FALSE(rig.moving(Moves::Rate));
        CHECK_FALSE(rig.moving(Moves::Goto));
        driver.abort_slew();
        CHECK(advance_until(rig.clock, [&] {
            cel::poll_status_now_for_testing(driver);
            return alpacacore::test::error_code_of([&] { driver.pulse_guide(0, 100); }) == 0;
        }));
        driver.abort_slew();  // the next order starts from rest
    }
}

// The mount gets none of the stops, so the GOTO runs on, and the jog takes one axis from it only.
TEST_CASE("Celestron motion owner - a GOTO whose stops were lost still drives the axis no MoveAxis took (#4014)",
          "[celestron][telescope][pulseguide][motion-owner][goto-safety]") {
    const int jogged = GENERATE(0, 1);
    CAPTURE(jogged);
    NexstarRig rig(300, kKnownModel);
    rig.st->goto_never_ends = true;
    rig.driver->slew_to_coordinates_async(5.5, 20.0);
    REQUIRE(wait_until([&] { return rig.st->goto_count == 1; }, 5s));
    rig.st->silent = true;
    require_alpaca_error([&] { rig.driver->abort_slew(); }, alpacacore::AlpacaError::DriverException);
    rig.st->silent = false;
    rig.driver->move_axis(jogged, 0.5);
    REQUIRE(rig.axis[1 - jogged] == NexstarRig::Moves::Goto);
    CHECK(alpacacore::test::error_code_of([&] { rig.driver->pulse_guide(jogged == 0 ? 0 : 2, 100); }) ==
          alpacacore::AlpacaError::InvalidOperation);
    rig.driver->move_axis(jogged, 0.0);
    CHECK_FALSE(rig.moving(NexstarRig::Moves::Rate));
    CHECK_FALSE(rig.moving(NexstarRig::Moves::Goto));
}

// Only a GOTO that still runs keeps the axis that no MoveAxis took. The poll, which would ask the motor, is paused.
TEST_CASE("Celestron motion owner - a MoveAxis after a landing or a reconnect leaves no axis to a GOTO (#4014)",
          "[celestron][telescope][pulseguide][motion-owner][goto-safety]") {
    const Command reconnect = [](alpacacore::TelescopeDriver& d) {
        d.set_connected(false);
        d.set_connected(true);
    };
    const auto& [name, command] = GENERATE_COPY(table<const char*, Command>(
        {{"Park", kPark}, {"async", kSlewAsync}, {"sync", kSlew}, {"home", kFindHome}, {"reconnect", reconnect}}));
    CAPTURE(name);
    const bool ends_itself = std::string(name) != "reconnect";
    NexstarRig rig(6000, kKnownModel);
    if (!ends_itself) {
        rig.st->goto_never_ends = true;
        rig.driver->slew_to_coordinates_async(5.5, 20.0);
        REQUIRE(wait_until([&] { return rig.st->goto_count == 1; }, 5s));
    }
    alpacacore::test::call_stepping(rig.clock, [&] { command(*rig.driver); });
    if (std::string(name) == "home") {
        REQUIRE(cel::poll_status_now_for_testing(*rig.driver));
        CHECK(rig.st->home_status_polls == 2);  // once for each axis: a home that is done is not asked again
    }
    if (ends_itself) REQUIRE(advance_until(rig.clock, [&] { return !rig.driver->get_slewing(); }));
    if (rig.driver->get_at_park()) rig.driver->unpark();
    rig.driver->set_tracking(true);
    rig.driver->move_axis(0, 0.5);
    CHECK_NOTHROW(rig.driver->pulse_guide(0, 100));
    const int cancels = rig.st->cancel_goto_count;
    rig.driver->move_axis(0, 0.0);
    CHECK(rig.st->cancel_goto_count == cancels);  // the stop of its own axis only
}

// The mount answers a stop, but the GOTO runs on (#4014). Until a check has read the mount as still, or the motors as
// done, the GOTO keeps the axis that no MoveAxis took: the cap's stops are sent for both axes each time.
TEST_CASE("Celestron motion owner - the cap of a jog stops the GOTO again when the mount ignored its stop (#4014)",
          "[celestron][telescope][pulseguide][motion-owner][goto-safety][motion-limits]") {
    const int jogged = GENERATE(0, 1);
    const int ignored = GENERATE(1, 3);
    const bool hand_controller = GENERATE(true, false);
    CAPTURE(jogged, ignored, hand_controller);
    NexstarRig rig(6000, kKnownModel, hand_controller);
    if (!hand_controller) rig.driver->sync_to_coordinates(5.5, 20.0);
    rig.st->goto_never_ends = true;
    rig.driver->slew_to_coordinates_async(5.5, 20.0);
    REQUIRE(wait_until([&] { return rig.st->goto_count == (hand_controller ? 1 : 2); }, 5s));
    const auto cap = jog_capped(rig, jogged);
    rig.done_axis = jogged;  // without a hand controller, only the other motor can tell that the GOTO runs
    rig.st->ignore_cancels = ignored;
    std::string text;
    REQUIRE(alpacacore::test::step_until(rig.clock, [&] { return !(text = slewing_error(*rig.driver)).empty(); },
                                         {.on_thread = cap}));
    if (ignored == 1) {
        CHECK(rig.st->cancel_goto_count == 2);
        CHECK(text.find("the driver stopped it") != std::string::npos);
        // Read as still, so the GOTO is over. A pulse waits only for the check that starts tracking again (#4068).
        CHECK(alpacacore::test::step_until(rig.clock, [&] {
            return alpacacore::test::error_code_of([&] { rig.driver->pulse_guide(jogged == 0 ? 0 : 2, 100); }) == 0;
        }));
    } else {
        CHECK(rig.st->cancel_goto_count == 3);
        CHECK(text.find("the stop failed") != std::string::npos);
        CHECK(rig.st->goto_in_progress());
        rig.driver->move_axis(jogged, 0.0);
    }
    CHECK_FALSE(rig.st->goto_in_progress());
}

// The hand controller's GOTO flag says nothing about a home search, so the position of the homing axis has to.
TEST_CASE("Celestron motion owner - the cap of a jog over a FindHome sees that the homing axis moves on (#4014)",
          "[celestron][telescope][motion-owner][goto-safety][motion-limits]") {
    NexstarRig rig(6000, kKnownModel);
    rig.st->hold_home = true;
    rig.driver->find_home();
    const auto cap = jog_capped(rig, 1);
    rig.st->unsettled = true;  // RA only
    std::string text;
    REQUIRE(alpacacore::test::step_until(rig.clock, [&] { return !(text = slewing_error(*rig.driver)).empty(); },
                                         {.on_thread = cap}));
    CHECK(text.find("the stop failed") != std::string::npos);
    CHECK(rig.st->cancel_goto_count == 3);
    rig.st->unsettled = false;
}

TEST_CASE("Celestron motion owner - a MoveAxis after a stop that the mount ignored still knows of the GOTO (#4014)",
          "[celestron][telescope][pulseguide][motion-owner][goto-safety]") {
    enum class Stop : std::uint8_t { Abort, MoveAxisZero, Unpark, FailedSlew, FailedPark };
    const auto stop = GENERATE(Stop::Abort, Stop::MoveAxisZero, Stop::Unpark, Stop::FailedSlew, Stop::FailedPark);
    const int jogged = GENERATE(0, 1);
    const bool home = GENERATE(false, true);  // the motor says "slew done" during a home search, which proves nothing
    if (home && stop != Stop::Abort && stop != Stop::MoveAxisZero) return;
    CAPTURE(stop, jogged, home);
    NexstarRig rig(6000, kKnownModel);
    auto& driver = *rig.driver;
    rig.st->goto_never_ends = true;
    rig.st->hold_home = true;
    (home ? kFindHome : stop == Stop::Unpark || stop == Stop::FailedPark ? kPark : kSlewAsync)(driver);
    REQUIRE(wait_until([&] { return rig.st->goto_count + rig.st->level_start_count > 0; }, 5s));
    rig.st->ignore_cancels = 1;
    switch (stop) {
        case Stop::Abort:
            driver.abort_slew();
            break;
        case Stop::MoveAxisZero:
            driver.move_axis(0, 0.0);
            break;
        case Stop::Unpark:
            driver.unpark();
            break;
        case Stop::FailedSlew:
        case Stop::FailedPark:
            rig.st->malformed_slew_status = 1;  // three bad answers end the slew or Park with a stop
            REQUIRE(advance_until(rig.clock, [&] { return rig.st->cancel_goto_count == 1; }));
            REQUIRE(wait_until([&] { return !slewing_error(driver).empty(); }, 5s));
            rig.st->malformed_slew_status = 0;
            break;
    }
    REQUIRE(rig.st->goto_in_progress() != home);
    REQUIRE(rig.st->cancel_goto_count == 1);
    driver.move_axis(jogged, 0.5);
    cel::poll_status_now_for_testing(driver);  // the motor says that it still slews
    CHECK(alpacacore::test::error_code_of([&] { driver.pulse_guide(jogged == 0 ? 0 : 2, 100); }) ==
          alpacacore::AlpacaError::InvalidOperation);
    driver.move_axis(jogged, 0.0);
    CHECK(rig.st->cancel_goto_count == 2);
    CHECK_FALSE(rig.st->goto_in_progress());
}

// The other half: what the driver keeps ends with the check of the stop. The home search never reads as done here, as
// nothing says what a stopped one reports.
TEST_CASE("Celestron motion owner - a GOTO or FindHome that was stopped blocks no later pulse (#4014)",
          "[celestron][telescope][pulseguide][motion-owner][goto-safety]") {
    enum class End : std::uint8_t {
        Abort,
        AbortResent,
        Failure,
        RefusedCap,
        AbortAgain,
        AbortNotVerified,
        AllStopsLost,
        SlewOverJog,
        ParkBeforeGoto,
        RefusedStart,
        AbortAfterJog
    };
    const bool home = GENERATE(false, true);
    const auto end =
        GENERATE(End::Abort, End::AbortResent, End::Failure, End::RefusedCap, End::AbortAgain, End::AbortNotVerified,
                 End::AllStopsLost, End::SlewOverJog, End::ParkBeforeGoto, End::RefusedStart, End::AbortAfterJog);
    const int first_axis = GENERATE(0, 1);         // the axis that the client guides first, and the one that it jogs
    const bool move_axis = GENERATE(false, true);  // the last stop: AbortSlew or MoveAxis(axis, 0)
    const bool hand_controller = GENERATE(true, false);
    const bool stops_itself =
        end == End::Failure || end == End::RefusedCap || end == End::SlewOverJog || end == End::ParkBeforeGoto;
    if (stops_itself && move_axis) return;  // the client sends no stop here
    CAPTURE(home, end, first_axis, move_axis, hand_controller);
    alpacacore::test::Latch body;
    NexstarRig rig(300, kKnownModel, hand_controller);
    const alpacacore::test::ReleaseLatchOnExit release_body{body};
    auto& driver = *rig.driver;
    auto& seams = cel::nexstar_seams_for_testing(driver);
    const auto refuse = [](std::function<void()>) -> std::thread {
        throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
    };
    const auto stop = [&] { move_axis ? driver.move_axis(first_axis, 0.0) : driver.abort_slew(); };
    const auto pulse_code = [&](int axis) {
        return alpacacore::test::error_code_of([&] { driver.pulse_guide(axis == 0 ? 2 : 0, 100); });
    };
    const auto wait_error = [&](const char* text) {
        REQUIRE(alpacacore::test::step_until(rig.clock,
                                             [&] { return slewing_error(driver).find(text) != std::string::npos; }));
    };
    if (!hand_controller) driver.sync_to_coordinates(5.5, 20.0);
    rig.st->goto_never_ends = true;
    rig.st->hold_home = true;
    std::atomic<int> code_before_check{-1};
    const bool body_stops = end == End::SlewOverJog || end == End::ParkBeforeGoto;
    if (body_stops) {  // a client can guide before the check of such a stop has its thread
        seams.failure_stop.set([&](cel::FailureStopStep step) {
            if (step == cel::FailureStopStep::BeforeCheck) code_before_check = pulse_code(first_axis);
        });
    }
    if (end == End::Failure) (home ? rig.st->reject_level_start : rig.st->reject_goto) = true;
    alpacacore::test::error_code_of([&] { (home ? kFindHome : kSlewAsync)(driver); });
    if (end != End::Failure) {
        REQUIRE(wait_until([&] { return rig.moving(NexstarRig::Moves::Goto); }, 5s));
    }
    switch (end) {
        case End::Abort:
            stop();
            break;
        case End::AbortResent:
            rig.lose_cancels = 1;
            CHECK(alpacacore::test::error_code_of(stop) != 0);
            break;
        case End::Failure:
            REQUIRE(wait_until([&] { return !slewing_error(driver).empty(); }, 10s));
            break;
        case End::RefusedCap:
            seams.move_axis_cap_spawn.set(refuse);
            require_alpaca_error([&] { driver.move_axis(first_axis, 0.5); }, alpacacore::AlpacaError::DriverException);
            break;
        case End::AbortAgain:
            rig.lose_cancels = 1;
            CHECK(alpacacore::test::error_code_of(stop) != 0);
            stop();
            break;
        case End::AbortNotVerified:
            rig.st->unsettled = rig.st->invalid_mc_slew_status = true;  // the second one for no hand controller
            rig.st->ignore_cancels = 3;
            stop();
            wait_error("still reports motion");
            rig.st->unsettled = rig.st->invalid_mc_slew_status = false;
            rig.st->ignore_cancels = 0;
            stop();
            break;
        case End::AllStopsLost:
            rig.lose_cancels = 1000;
            CHECK(alpacacore::test::error_code_of(stop) != 0);
            wait_error("still reports motion");
            rig.lose_cancels = 0;
            stop();
            break;
        case End::SlewOverJog:
            driver.move_axis(first_axis, 0.5);
            rig.lose_cancels = 1;
            driver.slew_to_coordinates_async(5.5, 20.0);
            wait_error("the running MoveAxis could not be stopped");
            break;
        case End::ParkBeforeGoto:
            seams.slew_spawn.set(alpacacore::test::spawn_held_by(body));
            if (!hand_controller) driver.move_axis(first_axis, 0.5);
            driver.park();
            REQUIRE(body.wait_entered());
            rig.st->aligned = false;
            if (!hand_controller) rig.lose_cancels = 1;  // no alignment to lose, so the stop of the MoveAxis is lost
            body.release();
            REQUIRE(wait_until([&] { return !slewing_error(driver).empty(); }, 10s));
            break;
        case End::RefusedStart:  // it takes the mount from the check of the stop before
            stop();
            seams.slew_spawn.set(refuse);
            require_alpaca_error([&] { driver.slew_to_coordinates_async(5.5, 20.0); },
                                 alpacacore::AlpacaError::DriverException);
            break;
        case End::AbortAfterJog:
            driver.move_axis(first_axis, 0.5);
            stop();
            break;
    }
    // The stop is not checked yet. A pulse would end that check, also one on the axis of the MoveAxis (#4068).
    if (end == End::Abort || end == End::AbortResent || end == End::AbortAfterJog) {
        CHECK(pulse_code(first_axis) == alpacacore::AlpacaError::InvalidOperation);
    }
    CHECK(alpacacore::test::step_until(rig.clock, [&] {
        cel::poll_status_now_for_testing(driver);  // it asks the motors as well
        const int first = pulse_code(first_axis);
        return pulse_code(1 - first_axis) == 0 && first == 0;
    }));
    seams.failure_stop.set(nullptr);
    if (body_stops) CHECK(code_before_check == alpacacore::AlpacaError::InvalidOperation);
}

// The body of a failed slew or Park starts its check with no initiator lock, so a client's whole stop, with the start
// of its own check, can run first. The older check must not take the place of the newer one, which alone ends the
// record.
TEST_CASE(
    "Celestron motion owner - a client's stop before the check of a failed slew or Park keeps its own check (#4014)",
    "[celestron][telescope][pulseguide][motion-owner][goto-safety]") {
    const bool home = GENERATE(true, false);
    const bool park = GENERATE(true, false);
    const bool move_axis = GENERATE(false, true);  // the client's stop: AbortSlew or MoveAxis(axis, 0)
    const int axis = GENERATE(0, 1);
    const bool hand_controller = GENERATE(true, false);
    CAPTURE(home, park, move_axis, axis, hand_controller);
    alpacacore::test::Latch body;
    NexstarRig rig(300, kKnownModel, hand_controller);
    const alpacacore::test::ReleaseLatchOnExit release_body{body};
    auto& driver = *rig.driver;
    auto& seams = cel::nexstar_seams_for_testing(driver);
    if (!hand_controller) driver.sync_to_coordinates(5.5, 20.0);
    rig.st->goto_never_ends = true;
    rig.st->hold_home = true;
    (home ? kFindHome : kSlewAsync)(driver);
    REQUIRE(wait_until([&] { return rig.moving(NexstarRig::Moves::Goto); }, 5s));

    std::atomic<bool> stopped{false};
    std::atomic<int> stop_code{-1};
    seams.failure_stop.set([&](cel::FailureStopStep step) {
        if (step != cel::FailureStopStep::BeforeCheck || stopped.exchange(true)) return;  // the client's own check
        stop_code =
            alpacacore::test::worker_code_of([&] { move_axis ? driver.move_axis(axis, 0.0) : driver.abort_slew(); });
    });
    seams.slew_spawn.set(alpacacore::test::spawn_held_by(body));
    const bool lose_jog_stop = !home || !park || !hand_controller;  // else the Park fails on the alignment
    if (lose_jog_stop) driver.move_axis(axis, 0.5);
    (park ? kPark : kSlewAsync)(driver);
    REQUIRE(body.wait_entered());
    if (lose_jog_stop) {
        rig.lose_cancels = home ? 1 : 2;  // after a GOTO, the failure stop is lost too
    } else {
        rig.st->aligned = false;
    }
    body.release();
    REQUIRE(wait_until([&] { return stop_code != -1; }, 10s));
    CHECK(stop_code == 0);

    const auto pulse_code = [&](int guided) {
        return alpacacore::test::error_code_of([&] { driver.pulse_guide(guided == 0 ? 2 : 0, 100); });
    };
    CHECK(alpacacore::test::step_until(rig.clock, [&] {
        cel::poll_status_now_for_testing(driver);
        const int first = pulse_code(axis);
        return pulse_code(1 - axis) == 0 && first == 0;
    }));
    CHECK_FALSE(rig.moving(NexstarRig::Moves::Goto));
    CHECK_FALSE(rig.moving(NexstarRig::Moves::Rate));
    CHECK(alpacacore::test::step_until(rig.clock, [&] {
        cel::poll_status_now_for_testing(driver);
        return !driver.get_slewing();
    }));
    seams.failure_stop.set(nullptr);
}

// An Unpark with no Park in flight sends no stop, so it must not check one: the check would stop the home search, or
// take axes that have not started to move for a mount that stands still.
TEST_CASE("Celestron motion owner - an Unpark during a FindHome leaves the home search alone (#4014)",
          "[celestron][telescope][pulseguide][motion-owner][goto-safety]") {
    const bool position_changes = GENERATE(false, true);
    const bool hand_controller = GENERATE(true, false);
    CAPTURE(position_changes, hand_controller);
    NexstarRig rig(6000, kKnownModel, hand_controller);
    auto& driver = *rig.driver;
    rig.st->hold_home = true;
    driver.find_home();
    rig.st->unsettled = position_changes;
    driver.unpark();
    step_virtual(rig.clock, 3s);
    CHECK(rig.st->cancel_goto_count == 0);
    CHECK(zero_rate_stops(*rig.st, 0) + zero_rate_stops(*rig.st, 1) == 0);
    CHECK(driver.get_slewing());
    CHECK(alpacacore::test::error_code_of([&] { driver.pulse_guide(0, 100); }) ==
          alpacacore::AlpacaError::InvalidOperation);
    rig.st->unsettled = rig.st->hold_home = false;
    REQUIRE(cel::poll_status_now_for_testing(driver));
    CHECK(driver.get_at_home());
    CHECK_FALSE(driver.get_slewing());
}

// The jog ends with its own stop, and FindHome is only on the wire: the RA motor homes and Dec waits for its command.
TEST_CASE("Celestron motion owner - Slewing is true while the commands of a FindHome are on the wire (#4014)",
          "[celestron][telescope][motion-owner][goto-safety]") {
    const int jogged = GENERATE(-1, 0, 1);  // -1: from rest
    CAPTURE(jogged);
    alpacacore::test::Latch dec;
    NexstarRig rig(6000, kKnownModel);
    const alpacacore::test::ReleaseLatchOnExit release_dec{dec};
    if (jogged >= 0) rig.driver->move_axis(jogged, 0.5);
    rig.hold_dec_home = &dec;
    auto home = std::async(std::launch::async, [&] { rig.driver->find_home(); });
    REQUIRE(dec.wait_entered());
    CHECK(rig.driver->get_slewing());
    dec.release();
    REQUIRE_NOTHROW(home.get());
    CHECK(rig.driver->get_slewing());
    REQUIRE(cel::poll_status_now_for_testing(*rig.driver));
    CHECK_FALSE(rig.driver->get_slewing());
}

// #4029: the mount answers the stop of a home search and moves on, and a client takes the mount from the sender of that
// stop, so no check of the stop starts. The stop is owed.
TEST_CASE("Celestron motion owner - a home search's stop that lost its check is sent by the next Connect (#4029)",
          "[celestron][telescope][motion-owner][goto-safety]") {
    enum class Stop : std::uint8_t { ReplacedJog, FailedSlew, FailedPark, Cap };
    const auto stop = GENERATE(Stop::ReplacedJog, Stop::FailedSlew, Stop::FailedPark, Stop::Cap);
    const bool disconnect = GENERATE(true, false);        // else a newer MoveAxis takes the mount
    if (stop == Stop::FailedPark && !disconnect) return;  // a Park refuses the MoveAxis
    CAPTURE(stop, disconnect);
    alpacacore::test::Latch wire;
    std::atomic<bool> disconnecting{false};
    std::atomic<int> queued{0};
    NexstarRig rig(1000, kKnownModel);
    const alpacacore::test::ReleaseLatchOnExit release_wire{wire};
    auto& driver = *rig.driver;
    auto& seams = cel::nexstar_seams_for_testing(driver);
    rig.st->hold_home = true;
    driver.find_home();
    const auto cap = jog_capped(rig, 0);  // Dec homes on
    if (stop == Stop::FailedSlew || stop == Stop::FailedPark) {
        rig.hold_after_loss = &wire;  // the stop of the jog is lost, which fails the body before its GOTO
        rig.lose_cancels = 1;
    } else {
        rig.hold_next_cancel = &wire;
    }
    if (stop == Stop::Cap) {
        REQUIRE(alpacacore::test::step_until(rig.clock, [&] { return wire.wait_entered(0ms); }, {.on_thread = cap}));
    } else {
        (stop == Stop::FailedPark ? kPark : kSlewAsync)(driver);
        REQUIRE(wire.wait_entered());
    }
    seams.send_queued.set([&queued] { ++queued; });
    // Released before the Disconnect has cancelled it, the body could still send its GOTO, which replaces the stop.
    seams.slew_cancelled.set([&disconnecting] { disconnecting = true; });
    auto client =
        std::async(std::launch::async, [&] { disconnect ? driver.set_connected(false) : driver.move_axis(0, 0.5); });
    // The Disconnect ends the sender before or after it starts the check of its stop: the stop is owed both ways.
    CHECK(wait_until([&] { return disconnect ? disconnecting.load() : queued == 1; }, 5s));
    wire.release();
    CHECK_NOTHROW(client.get());
    seams.send_queued.set({});
    driver.set_connected(false);
    seams.slew_cancelled.set({});
    const int stops = rig.st->cancel_goto_count;
    REQUIRE(stops == 1);
    REQUIRE(alpacacore::test::settle_connected(driver, true, std::chrono::seconds(10)));
    CHECK(rig.st->cancel_goto_count == stops + 1);
}

TEST_CASE("Celestron motion owner - a verified stop of a home search is not sent by the next Connect (#4029)",
          "[celestron][telescope][motion-owner][goto-safety]") {
    const bool cap_stop = GENERATE(false, true);
    CAPTURE(cap_stop);
    NexstarRig rig(6000, kKnownModel);
    auto& driver = *rig.driver;
    rig.st->hold_home = true;
    driver.find_home();
    if (cap_stop) {
        const auto cap = jog_capped(rig, 0);
        REQUIRE(alpacacore::test::step_until(
            rig.clock, [&] { return slewing_error(driver).find("the driver stopped it") != std::string::npos; },
            {.on_thread = cap}));
    } else {
        driver.abort_slew();
        REQUIRE(advance_until(rig.clock, [&] { return !driver.get_slewing(); }));
    }
    const int stops = rig.st->cancel_goto_count;
    REQUIRE(stops == 1);
    driver.set_connected(false);
    REQUIRE(alpacacore::test::settle_connected(driver, true, std::chrono::seconds(10)));
    CHECK(rig.st->cancel_goto_count == stops);
}

// #4029: the mount reads as at rest here, which proves nothing while no stop was answered: a slow
// motion reads the same.
TEST_CASE("Celestron motion owner - stops that the mount never answered are sent by the next Connect (#4029)",
          "[celestron][telescope][motion-owner][goto-safety]") {
    NexstarRig rig(300, kKnownModel);
    auto& driver = *rig.driver;
    driver.slew_to_coordinates_async(5.5, 20.0);
    REQUIRE(wait_until([&] { return rig.st->goto_count.load() > 0; }, 5s));
    rig.lose_cancels = 1000;
    require_alpaca_error([&] { driver.abort_slew(); }, alpacacore::AlpacaError::DriverException);
    REQUIRE(advance_until(rig.clock, [&] {
        return slewing_error(driver).find(alpacacore::util::kStopNotVerifiedText) != std::string::npos;
    }));
    for (int n = 0; n < 12; ++n) {  // past the 8 s hold of Slewing, in which the poll does not read it
        step_virtual(rig.clock, 1s);
        REQUIRE(cel::poll_status_now_for_testing(driver));
    }
    driver.set_connected(false);
    rig.lose_cancels = 0;
    REQUIRE(rig.st->cancel_goto_count == 0);
    REQUIRE(alpacacore::test::settle_connected(driver, true, std::chrono::seconds(10)));
    CHECK(rig.st->cancel_goto_count == 1);
}

// The cases below come from the weekly mutation run (#4125): each one fails with one edit that no earlier case saw.

namespace {

const std::function<std::thread(std::function<void()>)> kRefuseThread = [](std::function<void()>) -> std::thread {
    throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
};

// Runs `stop` and returns the thread of the stop check that it starts, so a case can step the clock while it holds
// another body off the clock.
std::thread::id stop_check_of(alpacacore::TelescopeDriver& driver, const std::function<void()>& stop) {
    std::promise<std::thread::id> started;
    auto& seam = cel::nexstar_seams_for_testing(driver).stop_verify_spawn;
    seam.set([&started](std::function<void()> body) {
        std::thread thread(std::move(body));
        started.set_value(thread.get_id());
        return thread;
    });
    stop();
    seam.set([](std::function<void()> body) { return std::thread(std::move(body)); });
    auto id = started.get_future();
    REQUIRE(id.wait_for(5s) == std::future_status::ready);
    return id.get();
}

bool slewing_ends(NexstarRig& rig, std::thread::id check) {
    return alpacacore::test::step_until(rig.clock, [&] { return !rig.driver->get_slewing(); }, {.on_thread = check});
}

int pulse_code(alpacacore::TelescopeDriver& driver, int axis) {
    return alpacacore::test::error_code_of([&] { driver.pulse_guide(axis == 0 ? 2 : 0, 100); });
}

std::string last_tracking_write(FakeCelestronHandset& st) {
    std::lock_guard<std::mutex> lock(st.command_mutex);
    std::string last;
    for (const auto& command : st.commands) {
        if (command[0] == 'T') last = command;
    }
    return last;
}

}  // namespace

// The MoveAxis is refused and its axis was stopped, so nothing moves the axis any more.
TEST_CASE("Celestron motion owner - a MoveAxis whose cap was refused leaves its axis free for a pulse (#4125)",
          "[celestron][telescope][pulseguide][motion-owner][motion-limits]") {
    const int axis = GENERATE(0, 1);
    CAPTURE(axis);
    NexstarRig rig;
    cel::nexstar_seams_for_testing(*rig.driver).move_axis_cap_spawn.set(kRefuseThread);
    require_alpaca_error([&] { rig.driver->move_axis(axis, 0.5); }, alpacacore::AlpacaError::DriverException);
    CHECK_FALSE(rig.driver->get_slewing());
    CHECK(pulse_code(*rig.driver, axis) == 0);
}

// #4068: the mode goes back as it was, not as any mode that tracks.
TEST_CASE("Celestron motion owner - an AbortSlew after a Park's tracking stop gives back the same mode (#4125)",
          "[celestron][telescope][motion-owner]") {
    NexstarRig rig(6000, kKnownModel);
    auto& driver = *rig.driver;
    auto& seams = cel::nexstar_seams_for_testing(driver);
    std::atomic<int> abort_code{-1};
    seams.slew_body.set([&](cel::SlewBodyStep step) -> cel::SlewBodyHook {
        if (step != cel::SlewBodyStep::ParkTrackingStopped) return {};
        return [&](const cel::SlewBodyStopReason&) {
            abort_code = alpacacore::test::worker_code_of([&] { driver.abort_slew(); });
        };
    });
    driver.park();
    REQUIRE(advance_until(rig.clock, [&] { return abort_code != -1; }));
    REQUIRE(abort_code == 0);
    REQUIRE(advance_until(rig.clock, [&] { return rig.st->t_count >= 2; }));
    CHECK(last_tracking_write(*rig.st) == std::string("T\x02"));  // the mode that `t` answered before the Park
    CHECK_FALSE(driver.get_at_park());
}

// A session that a Disconnect ends during the stop of a failure owes nothing when the mount answered that stop, and the
// stop when it did not.
// Falsified by: celestron_telescope_driver.cpp fail_park() dropping "|| !stop_error.empty()" (the lost stop is not sent
// again).
TEST_CASE("Celestron motion owner - a Disconnect during the stop of a failure owes a stop only if it was lost (#4125)",
          "[celestron][telescope][motion-owner][goto-safety]") {
    const bool park = GENERATE(false, true);
    const bool lost = GENERATE(false, true);
    CAPTURE(park, lost);
    alpacacore::test::Latch wire;
    std::atomic<bool> disconnecting{false};
    NexstarRig rig(1000, kKnownModel);
    const alpacacore::test::ReleaseLatchOnExit release_wire{wire};
    auto& driver = *rig.driver;
    auto& seams = cel::nexstar_seams_for_testing(driver);
    rig.st->reject_goto = true;
    rig.hold_next_cancel = &wire;
    rig.lose_cancels = lost ? 1 : 0;
    (park ? kPark : kSlewAsync)(driver);
    REQUIRE(wire.wait_entered());
    seams.slew_cancelled.set([&disconnecting] { disconnecting = true; });
    auto client = std::async(std::launch::async, [&] { driver.set_connected(false); });
    CHECK(wait_until([&] { return disconnecting.load(); }, 5s));
    wire.release();
    CHECK_NOTHROW(client.get());
    seams.slew_cancelled.set({});
    REQUIRE(rig.st->cancel_goto_count == (lost ? 0 : 1));
    REQUIRE(alpacacore::test::settle_connected(driver, true, std::chrono::seconds(10)));
    CHECK(rig.st->cancel_goto_count == 1);
}

TEST_CASE("Celestron motion owner - a Disconnect in the settle time of a blocking slew ends it as NotConnected (#4125)",
          "[celestron][telescope][motion-owner]") {
    NexstarRig rig(6000, kKnownModel);
    auto& driver = *rig.driver;
    driver.set_slew_settle_time(60);
    std::atomic<int> code{-1};
    auto slew = alpacacore::test::async_on_clock(
        rig.clock, [&] { code = alpacacore::test::worker_code_of([&] { kSlew(driver); }); });
    REQUIRE(advance_until(rig.clock, [&] { return rig.st->t_count >= 1; }));
    step_virtual(rig.clock, 3s);
    REQUIRE(code == -1);  // it waits out the settle time
    driver.set_connected(false);
    REQUIRE(advance_until(rig.clock, [&] { return code != -1; }));
    slew.get();
    CHECK(code == alpacacore::AlpacaError::NotConnected);
}

// Nothing but the check of the stop can tell that the home search ended, so Slewing is true until it has.
TEST_CASE("Celestron motion owner - a refused start over a home search keeps Slewing true until its stop is checked",
          "[celestron][telescope][motion-owner][goto-safety]") {
    alpacacore::test::Latch body;
    NexstarRig rig(6000, kKnownModel);
    const alpacacore::test::ReleaseLatchOnExit release_body{body};
    auto& driver = *rig.driver;
    auto& spawn = cel::nexstar_seams_for_testing(driver).slew_spawn;
    rig.st->hold_home = true;
    driver.find_home();
    driver.move_axis(0, 0.5);  // Dec homes on
    spawn.set(alpacacore::test::spawn_held_by(body));
    kSlewAsync(driver);
    REQUIRE(body.wait_entered());
    spawn.set(kRefuseThread);
    const auto check = stop_check_of(
        driver, [&] { require_alpaca_error([&] { driver.park(); }, alpacacore::AlpacaError::DriverException); });
    CHECK(driver.get_slewing());
    CHECK(slewing_ends(rig, check));
    body.release();
}

// #4068: PulseGuide is refused while the check of a stopped GOTO runs. A check that ended without the tracking command,
// for any reason, refuses nothing more.
TEST_CASE("Celestron motion owner - a stop check that failed refuses no later pulse (#4125)",
          "[celestron][telescope][pulseguide][motion-owner][goto-safety]") {
    enum class Check : std::uint8_t { Refused, NotVerified, TrackingLost };
    const auto check = GENERATE(Check::Refused, Check::NotVerified, Check::TrackingLost);
    CAPTURE(check);
    NexstarRig rig(300, kKnownModel);
    auto& driver = *rig.driver;
    rig.st->goto_never_ends = true;
    kSlewAsync(driver);
    REQUIRE(wait_until([&] { return rig.st->goto_count == 1; }, 5s));
    driver.move_axis(0, 0.5);  // the slew ends here, so only the check of the stop can refuse a pulse
    if (check == Check::Refused) cel::nexstar_seams_for_testing(driver).stop_verify_spawn.set(kRefuseThread);
    if (check == Check::NotVerified) rig.st->unsettled = true;
    if (check == Check::TrackingLost) rig.st->reject_next_tracking_write = true;
    driver.move_axis(0, 0.0);
    const char* text = check == Check::Refused       ? "the stop check did not start"
                       : check == Check::NotVerified ? "still reports motion"
                                                     : "the tracking command failed";
    REQUIRE(
        alpacacore::test::step_until(rig.clock, [&] { return slewing_error(driver).find(text) != std::string::npos; }));
    rig.st->unsettled = false;
    cel::poll_status_now_for_testing(driver);  // the motors say that the GOTO is over
    CHECK(pulse_code(driver, 0) == 0);
    CHECK(pulse_code(driver, 1) == 0);
}

TEST_CASE("Celestron motion owner - a stop check that verified leaves the text of the failure as it was (#4125)",
          "[celestron][telescope][motion-owner]") {
    NexstarRig rig(300, kKnownModel);
    auto& driver = *rig.driver;
    rig.st->reject_goto = true;
    kSlewAsync(driver);
    REQUIRE(wait_until([&] { return rig.st->cancel_goto_count == 1; }, 10s));
    const int tracking_writes = rig.st->t_count;
    REQUIRE(advance_until(rig.clock, [&] { return rig.st->t_count > tracking_writes; }));  // the check has verified
    step_virtual(rig.clock, 1s);
    const std::string text = slewing_error(driver);
    REQUIRE_FALSE(text.empty());
    CHECK(text.back() != ' ');  // no separator with nothing behind it
}

// #4029: the time limit sent its stop and the mount answered it, but no read has shown the axis still.
TEST_CASE("Celestron motion owner - a time limit's stop that no read verified is sent by the next Connect (#4125)",
          "[celestron][telescope][motion-owner][motion-limits]") {
    NexstarRig rig(6000, kKnownModel);
    auto& driver = *rig.driver;
    const int before = zero_rate_stops(*rig.st, 0);
    const auto cap = jog_capped(rig, 0);
    rig.st->unsettled = true;
    REQUIRE(alpacacore::test::step_until(rig.clock, [&] { return zero_rate_stops(*rig.st, 0) > before; },
                                         {.on_thread = cap}));
    driver.set_connected(false);
    rig.st->unsettled = false;
    REQUIRE(rig.st->cancel_goto_count == 0);
    REQUIRE(alpacacore::test::settle_connected(driver, true, std::chrono::seconds(10)));
    CHECK(rig.st->cancel_goto_count == 1);
}

// #4029: a renewal that the mount did not answer gives the axis a new limit, but verifies no stop of the old one.
// Falsified by: celestron_telescope_driver.cpp move_axis() without its write to limit_stop_unverified_ (nothing owed).
TEST_CASE("Celestron motion owner - a limit's stop that no read verified stays owed after a lost renewal (#4029)",
          "[celestron][telescope][motion-owner][motion-limits]") {
    const bool answered = GENERATE(false, true);  // a renewal that the mount answered starts a new motion
    CAPTURE(answered);
    NexstarRig rig(300, kKnownModel);
    auto& driver = *rig.driver;
    const int before = zero_rate_stops(*rig.st, 0);
    const auto cap = jog_capped(rig, 0);
    rig.st->unsettled = true;
    REQUIRE(alpacacore::test::step_until(rig.clock, [&] { return zero_rate_stops(*rig.st, 0) > before; },
                                         {.on_thread = cap}));
    rig.st->silent = !answered;
    CHECK((alpacacore::test::error_code_of([&] { driver.move_axis(0, 0.5); }) == 0) == answered);
    rig.st->silent = false;
    driver.set_connected(false);
    rig.st->unsettled = false;
    REQUIRE(rig.st->cancel_goto_count == 0);
    REQUIRE(alpacacore::test::settle_connected(driver, true, std::chrono::seconds(10)));
    CHECK(rig.st->cancel_goto_count == (answered ? 0 : 1));
}

// #4029: the same lost renewal with no time limit's stop before it leaves nothing for the next Connect.
TEST_CASE("Celestron motion owner - a lost renewal of a MoveAxis that had no limit's stop owes none (#4029)",
          "[celestron][telescope][motion-owner][motion-limits]") {
    const int axis = GENERATE(0, 1);
    CAPTURE(axis);
    NexstarRig rig(300, kKnownModel);
    auto& driver = *rig.driver;
    driver.move_axis(axis, 0.5);
    rig.st->silent = true;
    CHECK(alpacacore::test::error_code_of([&] { driver.move_axis(axis, 0.5); }) != 0);
    rig.st->silent = false;
    driver.set_connected(false);
    REQUIRE(rig.st->cancel_goto_count == 0);
    REQUIRE(alpacacore::test::settle_connected(driver, true, std::chrono::seconds(10)));
    CHECK(rig.st->cancel_goto_count == 0);
}

// #3904: every stop is sent also when the mount answers none, and the next Connect sends them again.
TEST_CASE("Celestron motion owner - a Disconnect sends the stops of both axes to a mount that answers none (#4125)",
          "[celestron][telescope][motion-owner][motion-limits]") {
    NexstarRig rig(300, kKnownModel);
    auto& driver = *rig.driver;
    driver.move_axis(0, 0.5);
    driver.move_axis(1, 0.5);
    rig.st->silent = true;
    driver.set_connected(false);
    CHECK(wait_until([&] { return rig.dec_stop_received.load(); }, 5s));  // after RA's, which got no answer
    rig.st->silent = false;
    REQUIRE(rig.st->cancel_goto_count == 0);
    REQUIRE(alpacacore::test::settle_connected(driver, true, std::chrono::seconds(10)));
    CHECK(rig.st->cancel_goto_count == 1);
}

TEST_CASE("Celestron motion owner - a Disconnect waits for a slow answer to its MoveAxis stop (#4125)",
          "[celestron][telescope][motion-owner][motion-limits]") {
    NexstarRig rig(6000, kKnownModel);
    auto& driver = *rig.driver;
    driver.move_axis(0, 0.5);
    rig.next_stop_reply_delay_ms = 500;  // half of the time that a Disconnect gives its stops
    driver.set_connected(false);
    REQUIRE(rig.next_stop_reply_delay_ms == 0);
    REQUIRE(alpacacore::test::settle_connected(driver, true, std::chrono::seconds(10)));
    CHECK(rig.st->cancel_goto_count == 0);  // the stop was answered, so none is owed
}

// #3907: the windows of a failed pulse end with it, and with them what they hold for the other axis.
TEST_CASE("Celestron motion owner - a failed pulse keeps no window for the pulse after it (#4125)",
          "[celestron][telescope][pulseguiding][motion-owner]") {
    const int axis = GENERATE(0, 1);
    CAPTURE(axis);
    NexstarRig rig;
    auto& driver = *rig.driver;
    cel::nexstar_seams_for_testing(driver).pulse_chunk.set([] { throw std::runtime_error("failed rearm"); });
    REQUIRE(rig.clock.wait_for_waiters(1, 5s));
    const auto idle = rig.clock.waiter_count();
    driver.pulse_guide(axis == 0 ? 3 : 0, 20000);
    REQUIRE(rig.clock.wait_for_waiters(idle + 1, 5s));
    step_virtual(rig.clock, 2750ms);
    REQUIRE(wait_until(
        [&] { return alpacacore::test::error_code_of([&] { (void)driver.get_is_pulse_guiding(); }) != 0; }, 5s));
    // The other axis reads what the mount reports again, not the value that the pulse held for it.
    rig.st->set_position("22AB0500,30000500#");
    REQUIRE(cel::poll_status_now_for_testing(driver));
    if (axis == 0) {
        CHECK(std::abs(driver.get_declination() - 67.5) < 0.1);
    } else {
        CHECK(std::abs(driver.get_right_ascension() - 3.25) < 0.01);
    }
    CHECK(pulse_code(driver, 1 - axis) == 0);
    step_virtual(rig.clock, 2s);  // the 100 ms pulse and its 1 s completion delay
    CHECK_FALSE(driver.get_is_pulse_guiding());
}

// #3306: only the motor that the GOTO still drives is asked. The other one jogs, so its answer says nothing.
TEST_CASE("Celestron motion owner - the end of a GOTO that a jog took one axis from leaves no axis to it (#4125)",
          "[celestron][telescope][pulseguide][motion-owner][goto-safety]") {
    const int jogged = GENERATE(0, 1);
    CAPTURE(jogged);
    NexstarRig rig(6000, kKnownModel);
    auto& driver = *rig.driver;
    rig.st->goto_never_ends = true;
    kSlewAsync(driver);
    REQUIRE(wait_until([&] { return rig.st->goto_count == 1; }, 5s));
    driver.move_axis(jogged, 0.5);
    REQUIRE(pulse_code(driver, 1 - jogged) == alpacacore::AlpacaError::InvalidOperation);
    rig.done_axis = 1 - jogged;
    REQUIRE(cel::poll_status_now_for_testing(driver));
    CHECK(pulse_code(driver, 1 - jogged) == 0);
    const int cancels = rig.st->cancel_goto_count;
    driver.move_axis(jogged, 0.0);
    CHECK(rig.st->cancel_goto_count == cancels);  // no axis is left to the GOTO, so only the jog is stopped
}

TEST_CASE("Celestron motion owner - a landed blocking slew keeps neither axis (#4125)",
          "[celestron][telescope][pulseguide][motion-owner]") {
    const int axis = GENERATE(0, 1);
    CAPTURE(axis);
    NexstarRig rig(6000, kKnownModel);
    alpacacore::test::call_stepping(rig.clock, [&] { kSlew(*rig.driver); });
    CHECK(pulse_code(*rig.driver, axis) == 0);
}

// An AbortSlew takes the mount from the blocking slew, so Slewing says what the stop check found, not that the call of
// the slew has yet to return.
TEST_CASE("Celestron motion owner - Slewing ends with an AbortSlew before the blocking slew returns (#4125)",
          "[celestron][telescope][motion-owner]") {
    alpacacore::test::Latch read;
    std::atomic<bool> held{false};
    NexstarRig rig(6000, kKnownModel);
    const alpacacore::test::ReleaseLatchOnExit release_read{read};
    auto& driver = *rig.driver;
    auto& seams = cel::nexstar_seams_for_testing(driver);
    seams.slewing_read.set([&](cel::SlewingReadStep) {
        if (!held.exchange(true)) read.block();
    });
    std::atomic<int> code{-1};
    auto slew =
        std::async(std::launch::async, [&] { code = alpacacore::test::worker_code_of([&] { kSlew(driver); }); });
    REQUIRE(read.wait_entered());
    CHECK(driver.get_slewing());
    driver.abort_slew();
    CHECK(advance_until(rig.clock, [&] { return !driver.get_slewing(); }));
    REQUIRE(code == -1);
    read.release();
    CHECK(wait_until([&] { return code != -1; }, 5s));  // that read was the last: no further wait on the clock
    REQUIRE(advance_until(rig.clock, [&] { return code != -1; }));
    slew.get();
    CHECK(code == alpacacore::AlpacaError::InvalidOperation);
}

// The home search is the reason, whatever Tracking reads. A text about Tracking would send the client to turn it on.
TEST_CASE("Celestron motion owner - a pulse during a FindHome with tracking off is refused for the FindHome (#4125)",
          "[celestron][telescope][pulseguide][motion-owner]") {
    NexstarRig rig(6000, kKnownModel);
    auto& driver = *rig.driver;
    rig.st->hold_home = true;
    driver.set_tracking(false);
    driver.find_home();
    std::string text;
    CHECK(alpacacore::test::error_code_of([&] { driver.pulse_guide(0, 100); }, &text) ==
          alpacacore::AlpacaError::InvalidOperation);
    CHECK(text.find("Tracking") == std::string::npos);
    driver.abort_slew();
}

// AtHome raises the failure of a FindHome until the next command, and a stop that fails is a command too.
TEST_CASE("Celestron motion owner - a MoveAxis stop that fails ends the error of an older FindHome (#4125)",
          "[celestron][telescope][motion-owner]") {
    NexstarRig rig(300, kKnownModel);
    auto& driver = *rig.driver;
    rig.st->reject_level_start = true;
    require_alpaca_error([&] { driver.find_home(); }, alpacacore::AlpacaError::DriverException);
    // A pulse is accepted once the stop of the failure is checked: the next stop is for one axis.
    REQUIRE(advance_until(rig.clock, [&] { return pulse_code(driver, 1) == 0; }));
    require_alpaca_error([&] { (void)driver.get_at_home(); }, alpacacore::AlpacaError::DriverException);
    const int cancels = rig.st->cancel_goto_count;
    rig.st->silent = true;
    require_alpaca_error([&] { driver.move_axis(0, 0.0); }, alpacacore::AlpacaError::DriverException);
    REQUIRE(rig.st->cancel_goto_count == cancels);
    CHECK(alpacacore::test::error_code_of([&] { (void)driver.get_at_home(); }) == 0);
    CHECK(slewing_error(driver).find("MoveAxis stop failed") != std::string::npos);
    rig.st->silent = false;
}

// The 8 s hold of a GOTO ends with its failure (decision 0022 rule 2). Unpark clears the stored error, and Slewing then
// reads what the mount reports.
TEST_CASE("Celestron motion owner - a failed command whose stops were lost leaves no hold of Slewing (#4125)",
          "[celestron][telescope][motion-owner][goto-safety]") {
    enum class Failure : std::uint8_t { Slew, BlockingSlew, Park, FindHome, Unpark };
    const auto failure =
        GENERATE(Failure::Slew, Failure::BlockingSlew, Failure::Park, Failure::FindHome, Failure::Unpark);
    CAPTURE(failure);
    NexstarRig rig(300, kKnownModel);
    auto& driver = *rig.driver;
    const auto began = rig.clock.now();
    const bool goto_first = failure == Failure::FindHome || failure == Failure::Unpark;
    if (goto_first) {
        (failure == Failure::Unpark ? kPark : kSlewAsync)(driver);
        REQUIRE(wait_until([&] { return rig.st->goto_count == 1; }, 5s));
    }
    rig.st->reject_goto = rig.st->reject_level_start = true;
    rig.st->no_motion = true;
    rig.lose_cancels = 1000;
    alpacacore::test::error_code_of([&] {
        switch (failure) {
            case Failure::Slew:
                return kSlewAsync(driver);
            case Failure::BlockingSlew:
                return kSlew(driver);
            case Failure::Park:
                return kPark(driver);
            case Failure::FindHome:
                return kFindHome(driver);
            case Failure::Unpark:
                return driver.unpark();
        }
    });
    REQUIRE(alpacacore::test::step_until(rig.clock, [&] {
        return slewing_error(driver).find(alpacacore::util::kStopNotVerifiedText) != std::string::npos;
    }));
    driver.unpark();
    REQUIRE(cel::poll_status_now_for_testing(driver));
    REQUIRE(rig.clock.now() - began < 8s);
    CHECK_FALSE(driver.get_slewing());
}

// The Park body has read "still slewing" when the Unpark ends it. That read is about the motion that was stopped.
TEST_CASE("Celestron motion owner - a status read of a Park that an Unpark ended changes no Slewing (#4125)",
          "[celestron][telescope][motion-owner]") {
    alpacacore::test::Latch read;
    std::atomic<bool> held{false};
    std::atomic<bool> body_done{false};
    NexstarRig rig(6000, kKnownModel);
    const alpacacore::test::ReleaseLatchOnExit release_read{read};
    auto& driver = *rig.driver;
    auto& seams = cel::nexstar_seams_for_testing(driver);
    seams.slew_spawn.set([&body_done](std::function<void()> body) {
        return std::thread([body = std::move(body), &body_done] {
            body();
            body_done = true;
        });
    });
    seams.slewing_read.set([&](cel::SlewingReadStep) {
        if (!held.exchange(true)) read.block();
    });
    rig.st->goto_never_ends = true;
    driver.park();
    REQUIRE(advance_until(rig.clock, [&] { return held.load(); }));
    REQUIRE(slewing_ends(rig, stop_check_of(driver, [&] { driver.unpark(); })));
    read.release();
    REQUIRE(wait_until([&] { return body_done.load(); }, 5s));
    CHECK_FALSE(driver.get_slewing());
}

// #4014: the cap is all that is left to end the jog, and to say so.
TEST_CASE("Celestron motion owner - a cap reports after a refused start whose stops were lost (#4125)",
          "[celestron][telescope][motion-owner][goto-safety][motion-limits]") {
    alpacacore::test::Latch body;
    NexstarRig rig(300, kKnownModel);
    const alpacacore::test::ReleaseLatchOnExit release_body{body};
    auto& driver = *rig.driver;
    const auto cap = jog_capped(rig, 1);
    auto& spawn = cel::nexstar_seams_for_testing(driver).slew_spawn;
    spawn.set(alpacacore::test::spawn_held_by(body));
    kSlewAsync(driver);
    REQUIRE(body.wait_entered());
    spawn.set(kRefuseThread);
    rig.lose_cancels = 1000;
    require_alpaca_error([&] { driver.park(); }, alpacacore::AlpacaError::DriverException);
    CHECK(alpacacore::test::step_until(
        rig.clock, [&] { return slewing_error(driver).find("the driver stopped it") != std::string::npos; },
        {.on_thread = cap}));
    body.release();
}

// Without a hand controller the cap asks the motors. Something else than this driver moves the other one.
TEST_CASE("Celestron motion owner - the stop check of a cap asks only the motor that the driver moved (#4125)",
          "[celestron][telescope][motion-owner][motion-limits]") {
    const int axis = GENERATE(0, 1);
    CAPTURE(axis);
    NexstarRig rig(6000, kKnownModel, /*hand_controller=*/false);
    rig.st->goto_seen = rig.st->goto_never_ends = true;
    rig.done_axis = axis;
    const auto cap = jog_capped(rig, axis);
    CHECK(alpacacore::test::step_until(
        rig.clock, [&] { return slewing_error(*rig.driver).find("the driver stopped it") != std::string::npos; },
        {.on_thread = cap}));
}

// FindHome publishes nothing until the mount answers, so only the record of its start makes Slewing true.
TEST_CASE("Celestron motion owner - a stopped slew body does not end the start of a FindHome (#4125)",
          "[celestron][telescope][motion-owner]") {
    alpacacore::test::Latch body;
    alpacacore::test::Latch home;
    std::atomic<bool> body_done{false};
    NexstarRig rig(6000, kKnownModel);
    const alpacacore::test::ReleaseLatchOnExit release_body{body};
    const alpacacore::test::ReleaseLatchOnExit release_home{home};
    auto& driver = *rig.driver;
    cel::nexstar_seams_for_testing(driver).slew_spawn.set([&](std::function<void()> run) {
        return std::thread([&, run = std::move(run)] {
            body.block();
            run();
            body_done = true;
        });
    });
    kSlewAsync(driver);
    REQUIRE(body.wait_entered());
    REQUIRE(slewing_ends(rig, stop_check_of(driver, [&] { driver.abort_slew(); })));
    rig.hold_dec_home = &home;
    auto search = std::async(std::launch::async, [&] { driver.find_home(); });
    REQUIRE(home.wait_entered());
    REQUIRE(driver.get_slewing());
    body.release();
    REQUIRE(wait_until([&] { return body_done.load(); }, 5s));
    CHECK(driver.get_slewing());
    home.release();
    CHECK_NOTHROW(search.get());
}

// A tracking write is on the wire, and the body waits for the send gate behind it. A client takes the mount from the
// body there, so the body sends nothing when the gate opens.
TEST_CASE("Celestron motion owner - a body that lost the mount at the send gate sends nothing (#4125)",
          "[celestron][telescope][motion-owner][goto-safety]") {
    enum class Send : std::uint8_t { GotoOverJog, ParkTrackingStop, TrackingRestore };
    const auto send = GENERATE(Send::GotoOverJog, Send::ParkTrackingStop, Send::TrackingRestore);
    CAPTURE(send);
    alpacacore::test::Latch wire;
    std::atomic<int> queued{0};
    std::atomic<bool> body_done{false};
    NexstarRig rig(6000, kKnownModel);
    const alpacacore::test::ReleaseLatchOnExit release_wire{wire};
    auto& driver = *rig.driver;
    auto& seams = cel::nexstar_seams_for_testing(driver);
    seams.slew_spawn.set([&body_done](std::function<void()> body) {
        return std::thread([body = std::move(body), &body_done] {
            body();
            body_done = true;
        });
    });
    std::future<void> tracking;
    std::atomic<bool> wire_held{false};
    const auto hold_the_wire = [&] {  // on the body's thread once it needs no more reads, or before the body starts
        if (wire_held.exchange(true)) return;
        seams.send_queued.set([&queued] { ++queued; });
        rig.hold_next_tracking = &wire;
        tracking = std::async(std::launch::async, [&] { driver.set_tracking(true); });
        wire.wait_entered();
    };
    if (send == Send::GotoOverJog) {
        driver.move_axis(0, 0.5);
        seams.slew_spawn.set([&](std::function<void()> body) {
            return std::thread([&, body = std::move(body)] {
                hold_the_wire();
                body();
                body_done = true;
            });
        });
        kSlewAsync(driver);
    } else if (send == Send::ParkTrackingStop) {
        seams.slewing_read.set([&](cel::SlewingReadStep) {
            if (rig.st->goto_count == 1 && !rig.st->goto_in_progress()) hold_the_wire();
        });
        kPark(driver);
    } else {
        seams.slew_body.set([&](cel::SlewBodyStep step) -> cel::SlewBodyHook {
            if (step != cel::SlewBodyStep::Landed) return {};
            return [&](const cel::SlewBodyStopReason&) { hold_the_wire(); };
        });
        driver.set_tracking(true);  // the mode that the held write sends again, so only the owner check stops the body
        kSlewAsync(driver);
    }
    if (send != Send::GotoOverJog) {
        REQUIRE(advance_until(rig.clock, [&] { return wire_held.load(); }));
    }
    REQUIRE(wait_until([&] { return queued == 1; }, 5s));
    const int tracking_writes = rig.st->t_count;
    auto client = std::async(std::launch::async,
                             [&] { send == Send::ParkTrackingStop ? driver.abort_slew() : driver.move_axis(0, 0.25); });
    REQUIRE(wait_until([&] { return queued == 2; }, 5s));
    wire.release();
    CHECK_NOTHROW(tracking.get());
    CHECK_NOTHROW(client.get());
    REQUIRE(wait_until([&] { return body_done.load(); }, 5s));
    CHECK(rig.st->t_count == tracking_writes + 1);  // the client's own
    if (send == Send::GotoOverJog) {
        CHECK(rig.st->cancel_goto_count == 0);
        CHECK(rig.st->goto_requests == 0);
    }
    seams.send_queued.set({});
}

// #3371: the cases below make the driver take, on every run, a branch that two of its threads reached by chance.

// AbortSlew stopped a MoveAxis, so its check owes no tracking and refuses no pulse. The pulse takes the mount from the
// check, between two of its reads or while one is on the wire, and the check reads and sends nothing more.
// Falsified by: celestron_telescope_driver.cpp verify_abort_stop() dropping "&& !lost_locked(watch)" from owns.
TEST_CASE("Celestron motion owner - a pulse during the check of a stopped MoveAxis ends the check (#3371)",
          "[celestron][telescope][pulseguide][motion-owner]") {
    const bool in_read = GENERATE(false, true);
    CAPTURE(in_read);
    alpacacore::test::Latch read;
    NexstarRig rig(6000, kKnownModel);
    const alpacacore::test::ReleaseLatchOnExit release_read{read};
    auto& driver = *rig.driver;
    driver.move_axis(0, 0.5);
    const int before = rig.st->received('L');
    if (in_read) rig.hold_next_goto_read = &read;
    const auto check = stop_check_of(driver, [&] { driver.abort_slew(); });
    REQUIRE(rig.clock.wait_for_waiter_thread(check, 5s));
    std::future<int> pulse;
    if (in_read) {
        rig.clock.advance(alpacacore::util::kStopVerifyPollInterval);
        REQUIRE(read.wait_entered());
        pulse = std::async(std::launch::async, [&] { return pulse_code(driver, 0); });
        CHECK(wait_until([&] { return driver.get_is_pulse_guiding(); }, 5s));  // it has RA, and waits for the wire
        read.release();
        CHECK(pulse.get() == 0);
    } else {
        CHECK(pulse_code(driver, 0) == 0);
    }
    const int goto_reads = rig.st->received('L').load();
    CHECK(goto_reads == before + (in_read ? 1 : 0));
    const int position_reads = rig.st->received('e').load();
    step_virtual(rig.clock, 6s);
    CHECK(rig.st->received('L').load() == goto_reads);
    CHECK(rig.st->received('e').load() == position_reads);
    CHECK(rig.st->cancel_goto_count == 1);
}

// The body of a failed slew has sent its stop. Before it starts its own check, a client's AbortSlew is sent and
// verified, or a client's MoveAxis takes the mount: the body has nothing left to check.
// Falsified by: celestron_telescope_driver.cpp start_stop_check() taking `watch` after the BeforeCheck seam (the older
// check then owns the mount, and reads it again).
TEST_CASE("Celestron motion owner - a failed slew starts no check once a client's command has the mount (#3371)",
          "[celestron][telescope][motion-owner][goto-safety]") {
    const bool jog = GENERATE(false, true);
    CAPTURE(jog);
    alpacacore::test::Latch body;
    std::atomic<bool> first{true};
    std::atomic<bool> body_done{false};
    NexstarRig rig(300, kKnownModel);
    const alpacacore::test::ReleaseLatchOnExit release_body{body};
    auto& driver = *rig.driver;
    auto& seams = cel::nexstar_seams_for_testing(driver);
    seams.slew_spawn.set([&body_done](std::function<void()> run) {
        return std::thread([run = std::move(run), &body_done] {
            run();
            body_done = true;
        });
    });
    seams.failure_stop.set([&](cel::FailureStopStep step) {
        if (step == cel::FailureStopStep::BeforeCheck && first.exchange(false)) body.block();
    });
    rig.st->reject_goto = true;
    rig.lose_cancels = 1;  // the stop of the failure is lost, so it needs a check
    kSlewAsync(driver);
    REQUIRE(body.wait_entered());
    if (jog) {
        driver.move_axis(0, 0.5);
    } else {
        REQUIRE(slewing_ends(rig, stop_check_of(driver, [&] { driver.abort_slew(); })));
    }
    const int reads = rig.st->received('L');
    const int stops = rig.st->cancel_goto_count;
    body.release();
    REQUIRE(wait_until([&] { return body_done.load(); }, 5s));
    step_virtual(rig.clock, 3s);
    CHECK(rig.st->received('L') == reads);
    CHECK(rig.st->cancel_goto_count == stops);
    CHECK(driver.get_slewing() == jog);
    seams.failure_stop.set(nullptr);
}

// The RA jog took one axis from a GOTO, and the poll reads that the Dec motor is done with it. A FindHome starts before
// the poll uses that answer, which is about the GOTO: the FindHome drives Dec on after a jog has taken RA from it.
// Falsified by: celestron_telescope_driver.cpp probe_leftover_axis() dropping "&& !lost_locked(watch)".
TEST_CASE("Celestron motion owner - an old answer of a motor does not free the axis of a newer FindHome (#3371)",
          "[celestron][telescope][pulseguide][motion-owner][goto-safety]") {
    std::atomic<bool> landed{false};
    std::atomic<int> home_code{-1};
    NexstarRig rig(6000, kKnownModel);
    auto& driver = *rig.driver;
    auto& seams = cel::nexstar_seams_for_testing(driver);
    rig.st->goto_never_ends = true;
    rig.st->hold_home = true;
    kSlewAsync(driver);
    REQUIRE(wait_until([&] { return rig.st->goto_count == 1; }, 5s));
    driver.move_axis(0, 0.5);
    REQUIRE(pulse_code(driver, 1) == alpacacore::AlpacaError::InvalidOperation);
    rig.done_axis = 1;
    seams.leftover_axis_read.set([&] {
        if (landed.exchange(true)) return;
        home_code = alpacacore::test::worker_code_of([&] { driver.find_home(); });
    });
    REQUIRE(cel::poll_status_now_for_testing(driver));
    seams.leftover_axis_read.set(nullptr);
    REQUIRE(home_code == 0);
    driver.move_axis(0, 0.5);
    CHECK(pulse_code(driver, 1) == alpacacore::AlpacaError::InvalidOperation);
    rig.st->hold_home = false;
    driver.abort_slew();
}

// A Park stops the running MoveAxis before its own GOTO, and an AbortSlew comes while that stop is on the wire: the
// GOTO is not sent.
// Falsified by: celestron_telescope_driver.cpp send_over_jogs_locked() dropping "if (!owns()) return;" after
// stop_replaced_jogs().
TEST_CASE("Celestron motion owner - an AbortSlew while a Park stops a MoveAxis keeps the Park's GOTO unsent (#3371)",
          "[celestron][telescope][motion-owner][goto-safety]") {
    alpacacore::test::Latch wire;
    std::atomic<bool> queued{false};
    NexstarRig rig(6000, kKnownModel);
    const alpacacore::test::ReleaseLatchOnExit release_wire{wire};
    auto& driver = *rig.driver;
    auto& seams = cel::nexstar_seams_for_testing(driver);
    driver.move_axis(0, 0.5);
    rig.hold_next_cancel = &wire;
    kPark(driver);
    REQUIRE(wire.wait_entered());
    seams.send_queued.set([&queued] { queued = true; });
    auto client = std::async(std::launch::async, [&] { driver.abort_slew(); });
    CHECK(wait_until([&] { return queued.load(); }, 5s));  // it has the mount, and waits for the send gate
    wire.release();
    CHECK_NOTHROW(client.get());
    seams.send_queued.set({});
    CHECK(advance_until(rig.clock, [&] { return !driver.get_slewing(); }));
    CHECK(rig.st->goto_requests == 0);
    CHECK(rig.st->cancel_goto_count == 2);
    CHECK_FALSE(driver.get_at_park());
}

// The Park runs out of time, and a Disconnect comes while its stop is on the wire: no read has shown the mount still,
// so the stop is owed although the mount answered it.
// Falsified by: celestron_telescope_driver.cpp fail_park() dropping "verify_stop ||".
TEST_CASE("Celestron motion owner - a Disconnect during the stop of a Park past its deadline owes the stop (#3371)",
          "[celestron][telescope][motion-owner][goto-safety]") {
    alpacacore::test::Latch wire;
    std::atomic<bool> disconnecting{false};
    NexstarRig rig(6000, kKnownModel);
    const alpacacore::test::ReleaseLatchOnExit release_wire{wire};
    auto& driver = *rig.driver;
    auto& seams = cel::nexstar_seams_for_testing(driver);
    rig.st->goto_never_ends = true;
    kPark(driver);
    REQUIRE(wait_until([&] { return rig.st->goto_count == 1; }, 5s));
    rig.hold_next_cancel = &wire;
    REQUIRE(
        alpacacore::test::step_until(rig.clock, [&] { return wire.wait_entered(0ms); }, {.step = 1s, .limit = 400s}));
    seams.slew_cancelled.set([&disconnecting] { disconnecting = true; });
    auto client = std::async(std::launch::async, [&] { driver.set_connected(false); });
    CHECK(wait_until([&] { return disconnecting.load(); }, 5s));
    wire.release();
    CHECK_NOTHROW(client.get());
    seams.slew_cancelled.set({});
    REQUIRE(rig.st->cancel_goto_count == 1);
    REQUIRE(alpacacore::test::settle_connected(driver, true, std::chrono::seconds(10)));
    CHECK(rig.st->cancel_goto_count == 2);
}

// #3921: the check of an AbortSlew that got no answer sends the stop again. A MoveAxis at rate 0 ends those resends, so
// it stops both axes itself, or the MoveAxis of the other axis runs on until its time limit. A jog of the session
// before has no limit any more.
TEST_CASE("Celestron motion owner - a MoveAxis stop after an unanswered stop of a jog stops both axes (#3921)",
          "[celestron][telescope][motion-owner][goto-safety]") {
    const bool reconnected = GENERATE(false, true);
    CAPTURE(reconnected);
    NexstarRig rig(300, kKnownModel);
    auto& driver = *rig.driver;
    driver.move_axis(1, 0.5);
    rig.lose_cancels = 1000;
    const auto check = stop_check_of(
        driver, [&] { require_alpaca_error([&] { driver.abort_slew(); }, alpacacore::AlpacaError::DriverException); });
    REQUIRE(rig.clock.wait_for_waiter_thread(check, 5s));
    if (reconnected) {
        driver.set_connected(false);
        REQUIRE(alpacacore::test::settle_connected(driver, true, std::chrono::seconds(10)));
        REQUIRE(advance_until(rig.clock, [&] {
            return slewing_error(driver).find(alpacacore::util::kStopNotVerifiedText) != std::string::npos;
        }));
    }
    rig.lose_cancels = 0;
    REQUIRE(rig.st->cancel_goto_count == 0);
    const int dec_stops = zero_rate_stops(*rig.st, 1);
    driver.move_axis(0, 0.0);
    CHECK(rig.st->cancel_goto_count == 1);
    CHECK(zero_rate_stops(*rig.st, 1) > dec_stops);
}

// #3921: a PulseGuide takes its axis, which would end the resends of a failed stop while the MoveAxis runs on.
TEST_CASE("Celestron motion owner - a PulseGuide waits for the resends of a failed stop (#3921)",
          "[celestron][telescope][pulseguide][motion-owner][goto-safety]") {
    NexstarRig rig(300, kKnownModel);
    auto& driver = *rig.driver;
    driver.move_axis(1, 0.5);
    rig.lose_cancels = 1000;
    const auto check = stop_check_of(
        driver, [&] { require_alpaca_error([&] { driver.abort_slew(); }, alpacacore::AlpacaError::DriverException); });
    REQUIRE(rig.clock.wait_for_waiter_thread(check, 5s));
    rig.lose_cancels = 0;
    CHECK(pulse_code(driver, 0) == alpacacore::AlpacaError::InvalidOperation);
    CHECK(alpacacore::test::step_until(rig.clock, [&] { return rig.st->cancel_goto_count > 0; }, {.on_thread = check}));
    // The mount stands still, and the check ends.
    CHECK(alpacacore::test::step_until(rig.clock, [&] { return pulse_code(driver, 0) == 0; }, {.on_thread = check}));
}

// #3921: the resends of a failed AbortSlew hold Slewing. The time limit of the MoveAxis ends them when it stops the
// axis: nothing moves then, so the site writes are accepted again.
TEST_CASE("Celestron motion owner - a MoveAxis limit after an AbortSlew that failed leaves nothing moving (#3921)",
          "[celestron][telescope][motion-owner][goto-safety][motion-limits]") {
    NexstarRig rig(300, kKnownModel);
    const auto cap = jog_capped(rig, 0);
    rig.lose_cancels = 1000;
    require_alpaca_error([&] { rig.driver->abort_slew(); }, alpacacore::AlpacaError::DriverException);
    require_alpaca_error([&] { rig.driver->set_site_latitude(10.0); }, alpacacore::AlpacaError::InvalidOperation);
    REQUIRE(alpacacore::test::step_until(
        rig.clock,
        [&] {
            return slewing_error(*rig.driver).find("the longest allowed; the driver stopped it") != std::string::npos;
        },
        {.on_thread = cap}));
    CHECK_NOTHROW(rig.driver->set_site_latitude(10.0));
}

// #3905: a MoveAxis at rate 0 ends the pulse chain on its axis before it sends anything. IsPulseGuiding and the
// position that the whole pulse would have reached end with it, also when the mount does not answer the stop.
TEST_CASE("Celestron motion owner - a MoveAxis at rate 0 that fails ends the pulse it cut short (#3905)",
          "[celestron][telescope][pulseguide][motion-owner]") {
    NexstarRig rig(300, kKnownModel);
    auto& driver = *rig.driver;
    const double ra = driver.get_right_ascension();
    driver.pulse_guide(3, 7000);  // more than one guide command long
    REQUIRE(driver.get_is_pulse_guiding());
    rig.st->silent = true;
    require_alpaca_error([&] { driver.move_axis(0, 0.0); }, alpacacore::AlpacaError::DriverException);
    rig.st->silent = false;
    CHECK_FALSE(driver.get_is_pulse_guiding());
    CHECK(driver.get_right_ascension() == Catch::Approx(ra).margin(1e-6));
}

// #2856, #3905: the stops that the driver itself sends end the MoveAxis in the lease book, or the lease would later
// stop an axis that no MoveAxis moves.
TEST_CASE("Celestron motion owner - a stop the driver sends for a MoveAxis ends it in the lease book (#3905)",
          "[celestron][telescope][motion-owner][move-axis-lease]") {
    NexstarRig rig;
    auto& book = rig.driver->move_axis_leases();
    const auto jog_ra = [&] {
        rig.driver->move_axis(0, 0.5);
        book.note_move_axis("client-1", 0, 0.5, std::chrono::steady_clock::now(), book.generation());
        REQUIRE(book.move_axis_running());
    };
    SECTION("a renewal whose time limit cannot start") {
        jog_ra();
        cel::nexstar_seams_for_testing(*rig.driver).move_axis_cap_spawn.set(kRefuseThread);
        require_alpaca_error([&] { rig.driver->move_axis(0, 1.0); }, alpacacore::AlpacaError::DriverException);
    }
    SECTION("a stop of the axis that an older FindHome drives") {
        rig.st->hold_home = true;
        rig.driver->find_home();
        jog_ra();
        rig.driver->move_axis(1, 0.0);  // it stops both axes
    }
    CHECK_FALSE(book.move_axis_running());
}

namespace {

// The MoveAxis of `axis` of the last session runs on: the mount answered no stop of that session, nor that of this
// Connect.
void connect_with_unstopped_axis(NexstarRig& rig, int axis) {
    auto& driver = *rig.driver;
    driver.move_axis(axis, 0.5);
    REQUIRE(rig.axis[axis] == NexstarRig::Moves::Rate);
    rig.lose_cancels = 1000;
    rig.lose_rate_stops = 1000;
    CHECK(alpacacore::test::error_code_of([&] { driver.abort_slew(); }) == alpacacore::AlpacaError::DriverException);
    CHECK_NOTHROW(driver.set_connected(false));
    REQUIRE(alpacacore::test::settle_connected(driver, true, std::chrono::seconds(10)));
    cel::set_status_poll_paused_for_testing(driver, true);
}

// The direction of a PulseGuide on `axis`: East on RA, North on Dec.
int pulse_direction(int axis) { return axis == 0 ? 2 : 0; }

}  // namespace

// #3921: the client's MoveAxis on one axis ends the check that would have sent the stops again, so the time limit
// of that MoveAxis stops the other axis as well.
// Falsified by: celestron_telescope_driver.cpp cap_stop_axes_locked() without may_run_unstopped_locked() (the other
// axis runs on).
TEST_CASE("Celestron motion owner - a MoveAxis limit stops the other axis that an unanswered stop left (#3921)",
          "[celestron][telescope][motion-owner][motion-limits][goto-safety]") {
    const bool resends_over = GENERATE(false, true);
    const int left = GENERATE(0, 1);
    CAPTURE(resends_over, left);
    NexstarRig rig(200, kKnownModel);
    auto& driver = *rig.driver;
    connect_with_unstopped_axis(rig, left);
    if (resends_over) {
        REQUIRE(advance_until(rig.clock, [&] {
            return slewing_error(driver).find(alpacacore::util::kStopNotVerifiedText) != std::string::npos;
        }));
    }
    REQUIRE(rig.axis[left] == NexstarRig::Moves::Rate);
    rig.lose_cancels = 0;
    rig.lose_rate_stops = 0;
    const auto cap = jog_capped(rig, 1 - left);
    CHECK(alpacacore::test::step_until(
        rig.clock,
        [&] { return slewing_error(driver).find("the longest allowed; the driver stopped it") != std::string::npos; },
        {.on_thread = cap}));
    CHECK(rig.axis[1 - left] == NexstarRig::Moves::Nothing);
    CHECK(rig.axis[left] == NexstarRig::Moves::Nothing);
    CHECK(pulse_code(driver, left) == 0);  // the answered stop ended the record
}

// #3921: an AbortSlew that fails too stopped neither axis. The MoveAxis that goes on and its renewal still know of the
// other one.
TEST_CASE("Celestron motion owner - a second unanswered stop keeps the axis that the first one left on record (#3921)",
          "[celestron][telescope][motion-owner][motion-limits][goto-safety]") {
    const int left = GENERATE(0, 1);
    CAPTURE(left);
    NexstarRig rig(200, kKnownModel);
    auto& driver = *rig.driver;
    connect_with_unstopped_axis(rig, left);
    rig.lose_cancels = 0;
    rig.lose_rate_stops = 0;
    REQUIRE_NOTHROW(driver.move_axis(1 - left, 0.5));
    rig.lose_cancels = 1000;
    rig.lose_rate_stops = 1000;
    require_alpaca_error([&] { driver.abort_slew(); }, alpacacore::AlpacaError::DriverException);
    rig.lose_cancels = 0;
    rig.lose_rate_stops = 0;
    const auto cap = jog_capped(rig, 1 - left);  // it ends the check that would have sent the stops again
    REQUIRE(rig.axis[left] == NexstarRig::Moves::Rate);
    CHECK(alpacacore::test::step_until(
        rig.clock,
        [&] { return slewing_error(driver).find("the longest allowed; the driver stopped it") != std::string::npos; },
        {.on_thread = cap}));
    CHECK(rig.axis[left] == NexstarRig::Moves::Nothing);
}

// #3921: a pulse does not end such a motion, so it does not keep the stop of the other axis' MoveAxis from it. That
// axis ran on with Slewing false, and every pulse on it was refused.
// Falsified by: celestron_telescope_driver.cpp move_axis() without may_run_unstopped_locked() in `unstopped`.
TEST_CASE("Celestron motion owner - a MoveAxis stop beside a pulse stops an axis that an unanswered stop left (#3921)",
          "[celestron][telescope][pulseguide][motion-owner][motion-limits][goto-safety]") {
    const bool by_limit = GENERATE(false, true);
    const int left = GENERATE(0, 1);
    CAPTURE(by_limit, left);
    NexstarRig rig(200, kKnownModel);
    auto& driver = *rig.driver;
    connect_with_unstopped_axis(rig, left);
    REQUIRE(advance_until(rig.clock, [&] {
        return slewing_error(driver).find(alpacacore::util::kStopNotVerifiedText) != std::string::npos;
    }));
    rig.lose_cancels = 0;
    rig.lose_rate_stops = 0;
    driver.pulse_guide(pulse_direction(left), 10000);
    if (by_limit) {
        const auto cap = jog_capped(rig, 1 - left);
        CHECK(alpacacore::test::step_until(rig.clock, [&] { return rig.axis[1 - left] == NexstarRig::Moves::Nothing; },
                                           {.on_thread = cap}));
    } else {
        REQUIRE_NOTHROW(driver.move_axis(1 - left, 0.5));
        REQUIRE_NOTHROW(driver.move_axis(1 - left, 0.0));
    }
    CHECK(rig.axis[1 - left] == NexstarRig::Moves::Nothing);
    CHECK(rig.axis[left] == NexstarRig::Moves::Nothing);
    cel::set_status_poll_paused_for_testing(driver, false);
    step_virtual(rig.clock, 15s);  // past the end of the pulse
    CHECK(rig.axis[left] == NexstarRig::Moves::Nothing);
    CHECK_FALSE(driver.get_is_pulse_guiding());
    CHECK(pulse_code(driver, left) == 0);
}

// #3921: the pulse of an axis that may still run would be lost in the motion, so it is refused until a stop of that
// axis was answered or a newer command took the axis.
// Falsified by: celestron_telescope_driver.cpp pulse_guide() testing goto_axes_ alone (the first check reads 0).
TEST_CASE("Celestron motion owner - a PulseGuide on an axis that an unanswered stop left running is refused (#3921)",
          "[celestron][telescope][pulseguide][motion-owner][goto-safety]") {
    const int left = GENERATE(0, 1);
    CAPTURE(left);
    NexstarRig rig(200, kKnownModel);
    auto& driver = *rig.driver;
    connect_with_unstopped_axis(rig, left);
    REQUIRE(advance_until(rig.clock, [&] {
        return slewing_error(driver).find(alpacacore::util::kStopNotVerifiedText) != std::string::npos;
    }));
    rig.lose_cancels = 0;
    rig.lose_rate_stops = 0;
    // No check runs any more, so a pulse can start before the MoveAxis.
    driver.pulse_guide(pulse_direction(left), 25000);
    REQUIRE_NOTHROW(driver.move_axis(1 - left, 0.5));
    CHECK(pulse_code(driver, left) == alpacacore::AlpacaError::InvalidOperation);
    SECTION("until a MoveAxis stop of that axis") {
        REQUIRE_NOTHROW(driver.move_axis(left, 0.0));
        REQUIRE(rig.axis[left] == NexstarRig::Moves::Nothing);
        CHECK(pulse_code(driver, left) == 0);
        REQUIRE_NOTHROW(driver.move_axis(1 - left, 0.4));  // a renewal finds nothing new on the other axis
        CHECK(pulse_code(driver, left) == 0);
    }
    SECTION("until a MoveAxis takes that axis, whose limit stops it alone") {
        const auto cap = jog_capped(rig, left);
        REQUIRE_NOTHROW(driver.move_axis(1 - left, 0.0));
        const int cancels = rig.st->cancel_goto_count;
        CHECK(alpacacore::test::step_until(rig.clock, [&] { return rig.axis[left] == NexstarRig::Moves::Nothing; },
                                           {.on_thread = cap}));
        CHECK(rig.st->cancel_goto_count == cancels);
    }
    SECTION("until a stop of both axes") {
        REQUIRE_NOTHROW(driver.abort_slew());
        REQUIRE(rig.axis[left] == NexstarRig::Moves::Nothing);
        CHECK(pulse_code(driver, left) == 0);
    }
    SECTION("until a slew takes both axes") {
        kSlewAsync(driver);
        REQUIRE(wait_until([&] { return rig.st->goto_count == 1; }, 5s));
        CHECK(advance_until(rig.clock, [&] { return pulse_code(driver, left) == 0; }));
    }
}
