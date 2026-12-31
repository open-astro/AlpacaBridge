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

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <functional>
#include <future>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>
#include <thread>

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
    std::atomic<alpacacore::test::Latch*> hold_next_cancel{nullptr};  // keeps the next GOTO cancel on the wire
    std::atomic<int> lose_cancels{0};                                 // this many cancels never reach the mount
    std::atomic<alpacacore::test::Latch*> hold_next_home{nullptr};    // keeps the next MC_LEVEL_START on the wire
    std::atomic<int> lose_rate_stops{0};                              // this many rate 0 frames never reach the mount
    std::unique_ptr<alpacacore::test::FakeMountServer> server;
    std::unique_ptr<alpacacore::TelescopeDriver> driver;

    explicit NexstarRig(int response_timeout_ms = 6000, char model = '0') {
        st = std::make_shared<FakeCelestronHandset>(clock, CelestronTracking::EqNorth, "12AB0500,20000500#");
        st->model_id.store(model);
        st->pier_side.store('0');
        server = std::make_unique<alpacacore::test::FakeMountServer>(
            [this, answer = st->responder()](const std::string& command) -> std::string {
                if (!command.empty() && command[0] == 'M') {
                    if (auto* latch = hold_next_cancel.exchange(nullptr)) latch->block();
                    if (lose_cancels > 0) {
                        --lose_cancels;
                        return {};
                    }
                }
                if (command.size() > 3 && command[0] == 'P' && command[3] == '\x0B') {
                    if (auto* latch = hold_next_home.exchange(nullptr)) latch->block();
                }
                if (command.size() > 5 && command[0] == 'P' &&
                    (command[3] == 6 || command[3] == 7 || command[3] == 36 || command[3] == 37) && command[4] == 0 &&
                    command[5] == 0 && lose_rate_stops > 0) {
                    --lose_rate_stops;
                    return {};
                }
                return answer(command);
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
    ~NexstarRig() {
        if (driver) driver->set_connected(false);
    }
};

// Steps the fake clock `span` in 250 ms steps, each settled.
void step_virtual(alpacacore::test::FakeTaskClock& clock, std::chrono::milliseconds span) {
    for (auto done = std::chrono::milliseconds(0); done < span; done += std::chrono::milliseconds(250)) {
        clock.advance(std::chrono::milliseconds(250));
        clock.wait_for_woken_settled(std::chrono::seconds(2));
    }
}

bool advance_until(alpacacore::test::FakeTaskClock& clock, const std::function<bool()>& pred, std::size_t waiters) {
    for (int i = 0; i < 200; ++i) {
        if (pred()) return true;
        if (!clock.wait_for_waiters(waiters, std::chrono::seconds(5))) break;
        clock.advance(std::chrono::milliseconds(250));
        clock.wait_for_woken_settled(std::chrono::seconds(2));
    }
    return pred();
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
    REQUIRE(advance_until(rig.clock, [&] { return alpacacore::test::park_done(*rig.driver); }, 2));
    REQUIRE(rig.driver->get_at_park());
    std::string parked_text;
    CHECK(alpacacore::test::error_code_of([&] { rig.driver->pulse_guide(2, 100); }, &parked_text) ==
          alpacacore::AlpacaError::InvalidWhileParked);
    CHECK(parked_text.find("slew, park or home is running") == std::string::npos);
    CHECK(rig.st->guide_command_count(0) == 0);

    rig.driver->unpark();
    REQUIRE(advance_until(rig.clock, [&] { return !rig.driver->get_at_park() && !rig.driver->get_slewing(); }, 1));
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
    cel::set_pulse_spawn_for_testing(*rig.driver, [](std::function<void()>) -> std::thread {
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
    rig.st->pier_hold_ms.store(1000);  // the flip decision's pier read now outlasts the 300 ms response timeout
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
    cel::set_pulse_spawn_for_testing(*rig.driver, [&chain_done](std::function<void()> body) {
        return std::thread([body = std::move(body), &chain_done] {
            body();
            chain_done.store(true);  // the chain made its chunk decision and returned
        });
    });
    cel::set_pulse_chunk_hook_for_testing(*rig.driver, [&] {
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
    cel::set_pulse_chunk_hook_for_testing(*rig.driver, [standard_error] {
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
    CHECK_FALSE(rig.driver->get_is_pulse_guiding());
}

// #3907: a chunk that fails after a newer pulse took its axis ends nothing: the correction is the newer pulse's.
TEST_CASE("Celestron motion owner - a failed chunk of a replaced pulse keeps the newer pulse's RA correction",
          "[celestron][telescope][pulseguiding][motion-owner]") {
    std::atomic<bool> chain_done{false};
    std::atomic<int> newer_code{-2};
    NexstarRig rig;
    cel::set_pulse_spawn_for_testing(*rig.driver, [&chain_done](std::function<void()> body) {
        return std::thread([body = std::move(body), &chain_done] {
            body();
            chain_done.store(true);
        });
    });
    cel::set_pulse_chunk_hook_for_testing(*rig.driver, [&] {
        // One chunk: no chain of its own, so no start() on this slot. It takes RA from the pulse this body runs.
        newer_code.store(alpacacore::test::worker_code_of([&] { rig.driver->pulse_guide(3, 1000); }));
        throw std::runtime_error("failed rearm");
    });
    REQUIRE(rig.clock.wait_for_waiters(1, 5s));
    const auto idle = rig.clock.waiter_count();
    const double measured = rig.driver->get_right_ascension();
    rig.driver->pulse_guide(3, 5000);
    REQUIRE(rig.clock.wait_for_waiters(idle + 1, 5s));
    step_virtual(rig.clock, 2750ms);
    REQUIRE(wait_until([&] { return chain_done.load(); }, 5s));
    REQUIRE(newer_code.load() == 0);
    // The fake mount does not move for a guide command, so only the newer pulse's correction moves the served RA.
    CHECK(std::abs(rig.driver->get_right_ascension() - measured) > 1e-5);
    CHECK(rig.driver->get_is_pulse_guiding());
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
        cel::set_move_axis_cap_spawn_for_testing(*rig.driver, [](std::function<void()>) -> std::thread {
            throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
        });
    } else {
        rig.driver->set_move_axis_time_limit(2s);
        // The cap body starts late, as on a loaded runner: a real-time scheduling delay, which the stepping below must
        // wait out (the CI flake of 2026-12-11 stepped past the cap's deadline before its body first waited).
        cel::set_move_axis_cap_spawn_for_testing(*rig.driver, [&cap_thread](std::function<void()> body) {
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

// Jogs `axis` under `limit` and returns the thread of the cap body once it waits on the task clock.
std::thread::id jog_capped(NexstarRig& rig, int axis, std::chrono::seconds limit = 2s) {
    std::thread::id cap;
    cel::set_move_axis_cap_spawn_for_testing(*rig.driver, [&cap](std::function<void()> body) {
        std::thread thread(std::move(body));
        cap = thread.get_id();
        return thread;
    });
    rig.driver->set_move_axis_time_limit(limit);
    rig.driver->move_axis(axis, 0.5);
    cel::set_move_axis_cap_spawn_for_testing(*rig.driver,
                                             [](std::function<void()> body) { return std::thread(std::move(body)); });
    REQUIRE(rig.clock.wait_for_waiter_thread(cap, 5s));
    return cap;
}

// Steps the clock until `pred` holds, each time once `body` (of a cap, slew or Park) waits on it: under load a body
// still in its exchanges must not see the steps go by.
bool step_body_until(NexstarRig& rig, std::thread::id body, const std::function<bool()>& pred) {
    for (int i = 0; i < 160 && !pred(); ++i) {
        if (!rig.clock.wait_for_waiter_thread(body, 5s)) break;
        rig.clock.advance(250ms);
        rig.clock.wait_for_woken_settled(2s);
    }
    return pred();
}

// Steps the clock until `pred` holds, each time only once `waiters` tasks wait on it. The paused status poll always is
// one. A task in an exchange that times out in real time must not see the steps go by: 15 s of them lose the link.
bool step_parked_until(NexstarRig& rig, std::size_t waiters, const std::function<bool()>& pred) {
    const auto deadline = std::chrono::steady_clock::now() + 60s;
    while (!pred() && std::chrono::steady_clock::now() < deadline) {
        if (!rig.clock.wait_for_waiters(waiters, 50ms)) continue;
        rig.clock.advance(250ms);
        rig.clock.wait_for_woken_settled(2s);
    }
    return pred();
}

// The slew and Park bodies that start from here wait for `latch` before their first line. `id` gets the thread of the
// newest one.
void hold_slew_bodies(NexstarRig& rig, alpacacore::test::Latch& latch, std::thread::id* id = nullptr) {
    cel::set_slew_spawn_for_testing(*rig.driver, [&latch, id](std::function<void()> body) {
        std::thread thread([&latch, body = std::move(body)] {
            latch.block();
            body();
        });
        if (id != nullptr) *id = thread.get_id();
        return thread;
    });
}

void refuse_slew_bodies(NexstarRig& rig) {
    cel::set_slew_spawn_for_testing(*rig.driver, [](std::function<void()>) -> std::thread {
        throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
    });
}

// Declared after the rig: a failed REQUIRE must not leave the rig's Disconnect waiting for a held body.
struct ReleaseOnExit {
    alpacacore::test::Latch& latch;
    ~ReleaseOnExit() { latch.release(); }
};

// Text that Slewing raises, or empty.
std::string slewing_error(alpacacore::TelescopeDriver& driver) {
    std::string text;
    alpacacore::test::error_code_of([&] { (void)driver.get_slewing(); }, &text);
    return text;
}

bool pulse_accepted(NexstarRig& rig, int direction) {
    return alpacacore::test::error_code_of([&] { rig.driver->pulse_guide(direction, 100); }) == 0;
}

// The driver still takes Dec as moved by a MoveAxis: a Disconnect sends the stop of such an axis only.
void check_disconnect_stops_dec(NexstarRig& rig) {
    const int stops = zero_rate_stops(*rig.st, 1);
    rig.driver->set_connected(false);
    CHECK(zero_rate_stops(*rig.st, 1) > stops);
}

// A GOTO that never lands, and every stop lost from its AbortSlew to the relink stop of the next Connect.
void lose_stops_across_reconnect(NexstarRig& rig) {
    rig.st->goto_never_ends.store(true);
    rig.driver->slew_to_coordinates_async(5.5, 20.0);
    REQUIRE(wait_until([&] { return rig.st->goto_count.load() == 1; }, 5s));
    rig.lose_cancels = 1000;
    rig.lose_rate_stops = 1000;
    require_alpaca_error([&] { rig.driver->abort_slew(); }, alpacacore::AlpacaError::DriverException);
    rig.driver->set_connected(false);
    rig.driver->set_connected(true);
    REQUIRE(rig.driver->get_connected());
    REQUIRE_FALSE(slewing_error(*rig.driver).empty());
}

}  // namespace

// #4014: the client disconnects while the Park or slew that replaces its MoveAxis still waits. The body never sends
// anything, so the Disconnect stops both axes, or owes the stops to the next Connect when the mount is silent.
TEST_CASE(
    "Celestron motion owner - a Disconnect before a waiting slew or Park has sent anything stops each jogging axis "
    "(#4014)",
    "[celestron][telescope][motion-owner][goto-safety][async]") {
    const bool park = GENERATE(false, true);
    const bool silent = GENERATE(false, true);
    CAPTURE(park, silent);
    alpacacore::test::Latch body;
    NexstarRig rig(300, kKnownModel);
    const ReleaseOnExit release_body{body};
    rig.driver->move_axis(0, 0.5);
    rig.driver->move_axis(1, 0.5);
    const int ra_stops = zero_rate_stops(*rig.st, 0);
    const int dec_stops = zero_rate_stops(*rig.st, 1);
    hold_slew_bodies(rig, body);
    (park ? kPark : kSlewAsync)(*rig.driver);
    REQUIRE(body.wait_entered());
    rig.st->silent.store(silent);
    {
        std::jthread disconnect([&] { rig.driver->set_connected(false); });
        // Real time for the Disconnect to cancel the body, which nothing shows. A body that runs before that stops the
        // axes itself, so the checks hold either way.
        std::this_thread::sleep_for(100ms);
        body.release();
    }
    CHECK((zero_rate_stops(*rig.st, 0) > ra_stops) != silent);
    CHECK((zero_rate_stops(*rig.st, 1) > dec_stops) != silent);
    rig.st->silent.store(false);
    const int cancels = rig.st->cancel_goto_count.load();
    const int stops_before_connect = zero_rate_stops(*rig.st, 1);
    rig.driver->set_connected(true);
    CHECK((rig.st->cancel_goto_count.load() > cancels) == silent);
    CHECK((zero_rate_stops(*rig.st, 1) > stops_before_connect) == silent);
}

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
    // The jog and its limit ended with that stop: nothing holds Slewing, and nothing stops the axis again.
    cel::set_status_poll_paused_for_testing(*rig.driver, false);
    CHECK(advance_until(rig.clock, [&] { return !rig.driver->get_slewing(); }, 1));
    step_virtual(rig.clock, 3s);
    CHECK(zero_rate_stops(*rig.st, 1) == sent);
    CHECK_FALSE(rig.driver->get_slewing());
}

// A jog runs until the stop in front of the GOTO, and so does its limit, which ends the jog only.
TEST_CASE("Celestron motion owner - the limit of a jog that a waiting slew or Park replaces ends the jog only (#4014)",
          "[celestron][telescope][motion-owner][goto-safety][motion-limits]") {
    const bool park = GENERATE(false, true);
    CAPTURE(park);
    std::thread::id slew;  // before the rig, whose spawn seam refers to it
    alpacacore::test::Latch body;
    NexstarRig rig(6000, kKnownModel);
    const ReleaseOnExit release_body{body};
    const auto cap = jog_capped(rig, 1);
    const int stops = zero_rate_stops(*rig.st, 1);
    std::atomic<bool> cap_reported{false};
    const alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Info, [&](auto, std::string_view message) {
        if (message.find("the driver stopped it") != std::string_view::npos) cap_reported = true;
    });
    hold_slew_bodies(rig, body, &slew);
    (park ? kPark : kSlewAsync)(*rig.driver);
    REQUIRE(body.wait_entered());
    REQUIRE(step_body_until(rig, cap, [&] { return cap_reported.load(); }));
    CHECK(zero_rate_stops(*rig.st, 1) > stops);
    CHECK(rig.driver->get_slewing());  // throws for a stored error
    body.release();
    REQUIRE(wait_until([&] { return rig.st->goto_count.load() == 1; }, 5s));
    REQUIRE(step_body_until(rig, slew, [&] { return !rig.driver->get_slewing(); }));
    CHECK(rig.driver->get_at_park() == park);
}

TEST_CASE("Celestron motion owner - a command that cannot stop the running MoveAxis is not sent (#4014)",
          "[celestron][telescope][motion-owner][goto-safety][motion-limits]") {
    const auto& [name, command] = GENERATE(
        table<const char*, Command>({{"Park", kPark}, {"async", kSlewAsync}, {"sync", kSlew}, {"home", kFindHome}}));
    CAPTURE(name);
    NexstarRig rig(300, kKnownModel);
    jog_capped(rig, 1);
    std::string error;  // from the call, or from Slewing for an async command
    const auto run = [&] {
        alpacacore::test::error_code_of(
            [&] { alpacacore::test::call_stepping(rig.clock, [&] { command(*rig.driver); }); }, &error);
    };
    SECTION("the stop of the failure works and ends the jog with its limit") {
        rig.lose_cancels = 1;
        run();
        if (error.empty()) {
            REQUIRE(wait_until([&] { return !(error = slewing_error(*rig.driver)).empty(); }, 10s));
        }
        CHECK(error.find("the running MoveAxis could not be stopped") != std::string::npos);
        CHECK(error.find("may still be moving") == std::string::npos);
        // Refused on an axis that a MoveAxis moves. The stop of the failure follows its text.
        CHECK(wait_until([&] { return pulse_accepted(rig, 0); }, 10s));
        const int stops = zero_rate_stops(*rig.st, 1);
        step_virtual(rig.clock, 6s);
        CHECK(zero_rate_stops(*rig.st, 1) == stops);
    }
    SECTION("no stop works, so the jog keeps its flag") {
        rig.lose_cancels = 1000;
        run();
        REQUIRE(wait_until([&] { return slewing_error(*rig.driver).find("may still be moving") != std::string::npos; },
                           10s));
        check_disconnect_stops_dec(rig);
    }
    CHECK(rig.st->goto_requests.load() == 0);
    CHECK(rig.st->level_start_count.load() == 0);
}

TEST_CASE("Celestron motion owner - Unpark before the Park's GOTO ends the MoveAxis that the Park replaces (#4014)",
          "[celestron][telescope][motion-owner][goto-safety][motion-limits]") {
    alpacacore::test::Latch body;
    NexstarRig rig(6000, kKnownModel);
    const ReleaseOnExit release_body{body};
    jog_capped(rig, 1);
    hold_slew_bodies(rig, body);
    rig.driver->park();
    REQUIRE(body.wait_entered());
    alpacacore::test::call_stepping(rig.clock, [&] { rig.driver->unpark(); });
    // Its stop is verified on the task clock, while the held Park body stays off it.
    CHECK(advance_until(rig.clock, [&] { return !rig.driver->get_slewing(); }, 1));
    const int stops = zero_rate_stops(*rig.st, 1);
    step_virtual(rig.clock, 4s);
    CHECK(zero_rate_stops(*rig.st, 1) == stops);
    CHECK_FALSE(rig.driver->get_slewing());
}

// The refused start replaced a slew that had sent nothing yet, so its stop is for the MoveAxis below both.
TEST_CASE("Celestron motion owner - a refused start over a waiting slew ends the MoveAxis both replace (#4014)",
          "[celestron][telescope][motion-owner][goto-safety][motion-limits]") {
    const bool stops_lost = GENERATE(false, true);
    CAPTURE(stops_lost);
    alpacacore::test::Latch body;
    NexstarRig rig(300, kKnownModel);
    const ReleaseOnExit release_body{body};
    jog_capped(rig, 1);
    hold_slew_bodies(rig, body);
    rig.driver->slew_to_coordinates_async(5.5, 20.0);
    REQUIRE(body.wait_entered());
    refuse_slew_bodies(rig);
    if (stops_lost) rig.lose_cancels = 1000;
    require_alpaca_error([&] { rig.driver->park(); }, alpacacore::AlpacaError::DriverException);
    body.release();    // the Disconnect waits for it
    if (stops_lost) {  // the axis may still turn: the jog keeps its flag
        check_disconnect_stops_dec(rig);
    } else {
        CHECK_FALSE(rig.driver->get_slewing());
        CHECK_NOTHROW(rig.driver->pulse_guide(0, 100));
    }
}

// A start that the slot refuses changes nothing: the jog runs on under its limit, which reports as before.
TEST_CASE("Celestron motion owner - a refused slew or Park leaves the MoveAxis its running limit (#4014)",
          "[celestron][telescope][motion-owner][goto-safety][motion-limits]") {
    const bool park = GENERATE(false, true);
    const bool abort_failed = GENERATE(false, true);
    CAPTURE(park, abort_failed);
    NexstarRig rig(300, kKnownModel);
    const auto cap = jog_capped(rig, 1);
    if (abort_failed) {
        rig.lose_cancels = 1;
        require_alpaca_error([&] { rig.driver->abort_slew(); }, alpacacore::AlpacaError::DriverException);
    }
    const int stops = zero_rate_stops(*rig.st, 1);
    refuse_slew_bodies(rig);
    require_alpaca_error([&] { (park ? kPark : kSlewAsync)(*rig.driver); }, alpacacore::AlpacaError::DriverException);
    if (abort_failed) {  // #3921: the start ended the check that sends the lost stops again, so it sends them itself
        CHECK(zero_rate_stops(*rig.st, 1) > stops);
        CHECK_FALSE(rig.driver->get_slewing());
        CHECK(pulse_accepted(rig, 0));
        return;
    }
    CHECK(rig.driver->get_slewing());  // the jog runs on, and no error is stored
    CHECK(zero_rate_stops(*rig.st, 1) == stops);
    CHECK(step_body_until(rig, cap, [&] {
        return slewing_error(*rig.driver).find("the longest allowed; the driver stopped it") != std::string::npos;
    }));
    CHECK(zero_rate_stops(*rig.st, 1) > stops);
}

// The waiting GOTO drives no axis yet, so the MoveAxis takes nothing over and the older jog keeps its own limit.
TEST_CASE(
    "Celestron motion owner - a MoveAxis over a waiting slew leaves the jog of the other axis its own limit (#4014)",
    "[celestron][telescope][motion-owner][goto-safety][motion-limits]") {
    alpacacore::test::Latch body;
    NexstarRig rig;
    const ReleaseOnExit release_body{body};
    const auto cap = jog_capped(rig, 1);
    hold_slew_bodies(rig, body);
    rig.driver->slew_to_coordinates_async(5.5, 20.0);
    REQUIRE(body.wait_entered());
    rig.driver->set_move_axis_time_limit(60s);
    rig.driver->move_axis(0, 0.5);
    const int ra_stops = zero_rate_stops(*rig.st, 0);
    const int dec_stops = zero_rate_stops(*rig.st, 1);
    // The slew is gone, so nothing but Slewing tells the client why Dec stopped.
    CHECK(step_body_until(rig, cap, [&] {
        return slewing_error(*rig.driver).find("the longest allowed; the driver stopped it") != std::string::npos;
    }));
    CHECK(zero_rate_stops(*rig.st, 1) > dec_stops);
    step_virtual(rig.clock, 2s);
    CHECK(zero_rate_stops(*rig.st, 0) == ra_stops);
    CHECK(rig.st->goto_requests.load() == 0);
}

// #3306 across the claim of a newer slew: the older GOTO or FindHome drives Dec until a stop reaches the mount, so a
// MoveAxis that replaces the newer slew first must still know it.
TEST_CASE(
    "Celestron motion owner - a MoveAxis over a waiting slew still knows the axis an older GOTO or FindHome drives "
    "(#4014)",
    "[celestron][telescope][motion-owner][goto-safety][motion-limits]") {
    const bool home = GENERATE(false, true);
    const bool stop_lost = GENERATE(false, true);  // the newer slew waits for its body to start, or for a lost stop
    CAPTURE(home, stop_lost);
    alpacacore::test::Latch wait;
    NexstarRig rig(300);
    const ReleaseOnExit release_wait{wait};
    rig.st->hold_home.store(home);
    rig.st->goto_never_ends.store(!home);
    (home ? kFindHome : kSlewAsync)(*rig.driver);
    REQUIRE(wait_until([&] { return rig.st->goto_count.load() + rig.st->level_start_count.load() > 0; }, 5s));
    const auto cap = jog_capped(rig, 0);
    REQUIRE_FALSE(pulse_accepted(rig, 0));
    if (stop_lost) {
        rig.lose_cancels = 1;
        rig.hold_next_cancel = &wait;
    } else {
        hold_slew_bodies(rig, wait);
    }
    rig.driver->slew_to_coordinates_async(7.5, 20.0);
    REQUIRE(wait.wait_entered());
    auto newer = std::async(std::launch::async,
                            [&] { return alpacacore::test::worker_code_of([&] { rig.driver->move_axis(0, 0.25); }); });
    // It claims the axis and retires the older limit in one step, then waits for the send gate.
    CHECK(wait_until([&] { return !rig.clock.waiter_threads().contains(cap); }, 5s));
    if (stop_lost) wait.release();
    REQUIRE(newer.get() == 0);
    CHECK_FALSE(pulse_accepted(rig, 0));
    const int cancels = rig.st->cancel_goto_count.load();
    const int dec_stops = zero_rate_stops(*rig.st, 1);
    rig.driver->move_axis(0, 0.0);
    CHECK(rig.st->cancel_goto_count.load() > cancels);
    CHECK(zero_rate_stops(*rig.st, 1) > dec_stops);
}

// The stops in front of the newer GOTO, or the limit of the jog before it, end the older GOTO on Dec as well.
TEST_CASE("Celestron motion owner - a slew over a MoveAxis ends the watch on the older GOTO (#4014)",
          "[celestron][telescope][motion-owner][goto-safety][motion-limits]") {
    const bool limit_first = GENERATE(false, true);
    CAPTURE(limit_first);
    std::thread::id slew;  // before the rig, whose spawn seam refers to it
    alpacacore::test::Latch body;
    std::atomic<bool> cap_reported{false};
    const alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Info, [&](auto, std::string_view message) {
        if (message.find("the driver stopped it") != std::string_view::npos) cap_reported = true;
    });
    NexstarRig rig;
    const ReleaseOnExit release_body{body};
    rig.driver->slew_to_coordinates_async(5.5, 20.0);
    REQUIRE(wait_until([&] { return rig.st->goto_count.load() == 1; }, 5s));
    const auto cap = jog_capped(rig, 0);
    REQUIRE_FALSE(pulse_accepted(rig, 0));
    hold_slew_bodies(rig, body, &slew);
    rig.driver->slew_to_coordinates_async(7.5, 20.0);
    REQUIRE(body.wait_entered());
    if (limit_first) {
        REQUIRE(step_body_until(rig, cap, [&] { return cap_reported.load(); }));
        CHECK(rig.st->cancel_goto_count.load() > 0);  // it stopped both axes
    }
    body.release();
    REQUIRE(wait_until([&] { return rig.st->goto_count.load() == 2; }, 5s));
    REQUIRE(step_body_until(rig, slew, [&] { return !rig.driver->get_slewing(); }));
    CHECK(pulse_accepted(rig, 0));  // no status poll ran that could have ended the watch
}

// The jog ends before the home search starts, and homing begins only once both axes have their command.
TEST_CASE("Celestron motion owner - Slewing is true while FindHome over a MoveAxis sends its commands (#4014)",
          "[celestron][telescope][motion-owner][goto-safety][async]") {
    const bool over_slew = GENERATE(false, true);  // with the body of a replaced slew that has not ended yet
    CAPTURE(over_slew);
    alpacacore::test::Latch body;
    alpacacore::test::Latch first;
    alpacacore::test::Latch second;
    std::atomic<bool> planned{false};
    NexstarRig rig;
    const ReleaseOnExit release_body{body};
    if (over_slew) {
        hold_slew_bodies(rig, body);
        rig.driver->slew_to_coordinates_async(5.5, 20.0);
        REQUIRE(body.wait_entered());
    }
    rig.driver->move_axis(1, 0.5);
    rig.hold_next_home = &first;
    auto home = std::async(std::launch::async,
                           [&] { return alpacacore::test::worker_code_of([&] { rig.driver->find_home(); }); });
    const ReleaseOnExit release_first{first};
    const ReleaseOnExit release_second{second};
    REQUIRE(first.wait_entered());
    CHECK(rig.driver->get_slewing());
    // The hand controller's flag covers a GOTO only, so a poll tick must not read it into Slewing here.
    const int flag_reads = rig.st->slew_status_polls.load();
    cel::set_status_poll_after_plan_hook_for_testing(*rig.driver, [&] { planned = true; });
    auto poll = std::async(std::launch::async, [&] { return cel::poll_status_now_for_testing(*rig.driver); });
    CHECK(wait_until([&] { return planned.load(); }, 5s));
    rig.hold_next_home = &second;
    first.release();
    REQUIRE(second.wait_entered());
    CHECK(rig.driver->get_slewing());
    second.release();
    REQUIRE(home.get() == 0);
    CHECK(poll.get());
    cel::set_status_poll_after_plan_hook_for_testing(*rig.driver, nullptr);
    CHECK(rig.st->slew_status_polls.load() == flag_reads);
    CHECK(rig.driver->get_slewing());
}

// The stop in front of the GOTO is on the wire when the client starts a new jog on the same axis.
TEST_CASE("Celestron motion owner - the stop of a replaced MoveAxis does not end a newer one (#4014)",
          "[celestron][telescope][motion-owner][goto-safety][motion-limits]") {
    alpacacore::test::Latch cancel;
    NexstarRig rig;
    const ReleaseOnExit release_cancel{cancel};
    const auto cap = jog_capped(rig, 1);
    rig.hold_next_cancel = &cancel;
    rig.driver->slew_to_coordinates_async(5.5, 20.0);
    REQUIRE(cancel.wait_entered());
    auto newer = std::async(std::launch::async,
                            [&] { return alpacacore::test::worker_code_of([&] { rig.driver->move_axis(1, 0.25); }); });
    // It claims the axis and retires the older limit in one step, then waits for the send gate.
    CHECK(wait_until([&] { return !rig.clock.waiter_threads().contains(cap); }, 5s));
    cancel.release();
    REQUIRE(newer.get() == 0);
    CHECK(rig.st->goto_requests.load() == 0);
    const int stops = zero_rate_stops(*rig.st, 1);
    CHECK(rig.driver->get_slewing());
    CHECK(wait_until(  // its limit still runs
        [&] {
            step_virtual(rig.clock, 250ms);
            return zero_rate_stops(*rig.st, 1) > stops;
        },
        10s));
}

// A MoveAxis has no end of its own, so the Disconnect stops it. A GOTO ends by itself and runs on.
TEST_CASE("Celestron motion owner - a Disconnect or a removal stops a running MoveAxis and leaves a GOTO alone (#4014)",
          "[celestron][telescope][motion-owner][goto-safety]") {
    const bool removed = GENERATE(false, true);
    CAPTURE(removed);
    NexstarRig rig;
    const auto end_session = [&] {
        if (removed) {
            rig.driver.reset();
        } else {
            rig.driver->set_connected(false);
        }
    };
    SECTION("MoveAxis") {
        rig.driver->move_axis(1, 0.5);
        const int ra_stops = zero_rate_stops(*rig.st, 0);
        const int dec_stops = zero_rate_stops(*rig.st, 1);
        end_session();
        CHECK(zero_rate_stops(*rig.st, 0) == ra_stops);
        CHECK(zero_rate_stops(*rig.st, 1) > dec_stops);
    }
    SECTION("GOTO") {
        rig.st->goto_never_ends.store(true);
        rig.driver->slew_to_coordinates_async(5.5, 20.0);
        REQUIRE(wait_until([&] { return rig.st->goto_count.load() == 1; }, 5s));
        const int passthroughs = rig.st->command_count('P');
        end_session();
        CHECK(rig.st->cancel_goto_count.load() == 0);
        CHECK(rig.st->command_count('P') == passthroughs);
    }
}

TEST_CASE(
    "Celestron motion owner - a Disconnect whose MoveAxis stop is not answered owes it to the next Connect (#4014)",
    "[celestron][telescope][motion-owner][goto-safety]") {
    NexstarRig rig(300);
    rig.driver->move_axis(1, 0.5);
    const int stops = zero_rate_stops(*rig.st, 1);
    rig.st->silent.store(true);
    rig.driver->set_connected(false);
    REQUIRE(rig.server->drop_connections());  // the fake has read the last stop frame too
    rig.st->silent.store(false);
    CHECK(zero_rate_stops(*rig.st, 1) == stops);
    rig.driver->set_connected(true);
    CHECK(zero_rate_stops(*rig.st, 1) > stops);
}

// #3905: a rate 0 that the mount did not answer says nothing about the axis. The jog keeps Slewing and its limit, and
// Slewing raises the failure.
TEST_CASE("Celestron motion owner - a MoveAxis at rate 0 that fails keeps Slewing and the limit (#3905)",
          "[celestron][telescope][motion-owner][goto-safety][motion-limits]") {
    NexstarRig rig(300, kKnownModel);
    const auto cap = jog_capped(rig, 1);
    rig.lose_rate_stops = 1;
    require_alpaca_error([&] { rig.driver->move_axis(1, 0.0); }, alpacacore::AlpacaError::DriverException);
    CHECK(slewing_error(*rig.driver).find("MoveAxis stop failed") != std::string::npos);
    CHECK_FALSE(pulse_accepted(rig, 0));  // refused on an axis that a MoveAxis moves
    const int stops = zero_rate_stops(*rig.st, 1);
    CHECK(step_body_until(rig, cap, [&] {
        return slewing_error(*rig.driver).find("the longest allowed; the driver stopped it") != std::string::npos;
    }));
    CHECK(zero_rate_stops(*rig.st, 1) > stops);
}

// #3905: the handset's position holds still here, as it reads during a jog slower than the still tolerance. The limit's
// stops that all got no answer must not count as verified by it.
TEST_CASE("Celestron motion owner - a MoveAxis limit whose stops are all lost is not reported as stopped (#3905)",
          "[celestron][telescope][motion-owner][goto-safety][motion-limits]") {
    NexstarRig rig(300, kKnownModel);
    const auto cap = jog_capped(rig, 1);
    const int stops = zero_rate_stops(*rig.st, 1);
    rig.lose_rate_stops = 1000;
    CHECK(step_body_until(rig, cap, [&] {
        return slewing_error(*rig.driver).find(alpacacore::util::kStopNotVerifiedText) != std::string::npos;
    }));
    CHECK(rig.lose_rate_stops.load() <= 997);
    CHECK(zero_rate_stops(*rig.st, 1) == stops);
    rig.lose_rate_stops = 0;
}

// #3905: a rate 0 to an axis that no MoveAxis moves has no limit to end the stored text, so only the call throws.
TEST_CASE("Celestron motion owner - a failed MoveAxis at rate 0 on an axis with no MoveAxis stores no error (#3905)",
          "[celestron][telescope][motion-owner][goto-safety]") {
    NexstarRig rig(300, kKnownModel);
    rig.lose_rate_stops = 1;
    require_alpaca_error([&] { rig.driver->move_axis(1, 0.0); }, alpacacore::AlpacaError::DriverException);
    CHECK(slewing_error(*rig.driver).empty());
    CHECK_FALSE(rig.driver->get_slewing());
}

// #3905: a MoveAxis at rate 0 ends the stop check of the AbortSlew before it. When it then fails with nothing jogging,
// the site and time writes must not stay refused as during a motion.
TEST_CASE("Celestron motion owner - a MoveAxis at rate 0 that fails during a stop check refuses no site write (#3905)",
          "[celestron][telescope][motion-owner]") {
    NexstarRig rig(300, kKnownModel);
    rig.driver->move_axis(1, 0.5);
    rig.driver->abort_slew();
    REQUIRE(rig.driver->get_slewing());  // the stop check runs
    rig.lose_rate_stops = 1;
    require_alpaca_error([&] { rig.driver->move_axis(1, 0.0); }, alpacacore::AlpacaError::DriverException);
    CHECK_FALSE(rig.driver->get_slewing());
    CHECK_NOTHROW(rig.driver->set_site_latitude(10.0));
}

// #3905: a MoveAxis took axis 0 from a GOTO, which drives axis 1 on. A stop of both axes that fails leaves that GOTO
// running, so the driver keeps watching axis 1, also when a poll tick ran while the stop was on the wire.
TEST_CASE("Celestron motion owner - a failed stop of both axes keeps the watch on the older GOTO (#3905)",
          "[celestron][telescope][pulseguide][motion-owner][goto-safety]") {
    alpacacore::test::Latch cancel;
    std::atomic<bool> planned{false};
    NexstarRig rig(300);
    const ReleaseOnExit release_cancel{cancel};
    rig.st->goto_never_ends.store(true);
    rig.driver->slew_to_coordinates_async(5.5, 20.0);
    REQUIRE(wait_until([&] { return rig.st->goto_count.load() == 1; }, 5s));
    rig.driver->move_axis(0, 0.5);
    REQUIRE_FALSE(pulse_accepted(rig, 0));  // the GOTO drives Dec on
    // The stop's GOTO cancel is held on the wire and then lost, and one poll tick runs meanwhile.
    rig.hold_next_cancel = &cancel;
    rig.lose_cancels = 1;
    std::future<int> stop;
    SECTION("MoveAxis at rate 0") {
        stop = std::async(std::launch::async,
                          [&] { return alpacacore::test::worker_code_of([&] { rig.driver->move_axis(0, 0.0); }); });
    }
    SECTION("AbortSlew") {
        stop = std::async(std::launch::async,
                          [&] { return alpacacore::test::worker_code_of([&] { rig.driver->abort_slew(); }); });
    }
    REQUIRE(cancel.wait_entered());
    cel::set_status_poll_after_plan_hook_for_testing(*rig.driver, [&] { planned = true; });
    auto poll = std::async(std::launch::async, [&] { return cel::poll_status_now_for_testing(*rig.driver); });
    CHECK(wait_until([&] { return planned.load(); }, 5s));  // the tick is past its look at the older GOTO
    cancel.release();
    CHECK(stop.get() == alpacacore::AlpacaError::DriverException);
    (void)poll.get();
    cel::set_status_poll_after_plan_hook_for_testing(*rig.driver, nullptr);
    CHECK_FALSE(pulse_accepted(rig, 0));  // still refused on the axis that the GOTO drives
    const int dec_stops = zero_rate_stops(*rig.st, 1);
    const int cancels = rig.st->cancel_goto_count.load();
    REQUIRE_NOTHROW(rig.driver->move_axis(0, 0.0));  // the stops are answered now
    CHECK(rig.st->cancel_goto_count.load() > cancels);
    CHECK(zero_rate_stops(*rig.st, 1) > dec_stops);  // both axes, not the MoveAxis axis alone
}

// #3905: the limit of the MoveAxis comes due while a stop of both axes gets no answer. Its own stop follows that one
// and must still stop the axis that the older FindHome drives, because nothing else watches that search.
TEST_CASE("Celestron motion owner - a MoveAxis limit due during a failing stop stops the older FindHome too (#3905)",
          "[celestron][telescope][motion-owner][goto-safety][motion-limits]") {
    const bool abort = GENERATE(true, false);
    CAPTURE(abort);
    alpacacore::test::Latch cancel;
    NexstarRig rig(300, kKnownModel);
    const ReleaseOnExit release_cancel{cancel};
    rig.st->hold_home.store(true);
    rig.driver->find_home();
    const auto cap = jog_capped(rig, 0);
    REQUIRE_FALSE(pulse_accepted(rig, 0));  // the home search drives Dec on
    const int dec_stops = zero_rate_stops(*rig.st, 1);
    rig.hold_next_cancel = &cancel;
    rig.lose_cancels = 1;
    rig.lose_rate_stops = 2;
    auto stop = std::async(std::launch::async, [&] {
        return alpacacore::test::worker_code_of([&] {
            if (abort) {
                rig.driver->abort_slew();
            } else {
                rig.driver->move_axis(0, 0.0);
            }
        });
    });
    REQUIRE(cancel.wait_entered());
    rig.clock.advance(2s);
    // The limit's stop now waits for the send gate, long before the three lost answers time out.
    REQUIRE(wait_until([&] { return !rig.clock.waiter_threads().contains(cap); }, 5s));
    cancel.release();
    REQUIRE(stop.get() == alpacacore::AlpacaError::DriverException);
    REQUIRE(rig.lose_rate_stops.load() == 0);
    CHECK(step_body_until(rig, cap, [&] {
        return slewing_error(*rig.driver).find("the longest allowed; the driver stopped it") != std::string::npos;
    }));
    CHECK(zero_rate_stops(*rig.st, 1) > dec_stops);
}

// #3905: an answered stop of both axes ends the watch on the older FindHome at once, not only at a later poll tick.
TEST_CASE("Celestron motion owner - an answered stop of both axes ends the watch on the older FindHome (#3905)",
          "[celestron][telescope][pulseguide][motion-owner]") {
    const bool abort = GENERATE(true, false);
    CAPTURE(abort);
    NexstarRig rig;
    rig.st->hold_home.store(true);
    rig.driver->find_home();
    rig.driver->move_axis(0, 0.5);
    REQUIRE_FALSE(pulse_accepted(rig, 0));  // the home search drives Dec on
    if (abort) {
        rig.driver->abort_slew();
    } else {
        rig.driver->move_axis(0, 0.0);
    }
    CHECK(pulse_accepted(rig, 0));
}

// #3905: a MoveAxis takes a FindHome over, so nothing completes the home search. Once the other axis of the search is
// done and the jog is stopped, nothing moves.
TEST_CASE("Celestron motion owner - Slewing reads false after a MoveAxis over FindHome was stopped (#3905)",
          "[celestron][telescope][motion-owner][goto-safety]") {
    NexstarRig rig;
    rig.st->hold_home.store(true);
    rig.driver->find_home();
    rig.driver->move_axis(0, 0.5);
    rig.st->hold_home.store(false);
    REQUIRE(cel::poll_status_now_for_testing(*rig.driver));  // one poll tick reads the Dec motor's search done
    REQUIRE(pulse_accepted(rig, 0));                         // nothing drives Dec any more
    rig.driver->move_axis(0, 0.0);
    CHECK_FALSE(rig.driver->get_slewing());
    CHECK_FALSE(rig.driver->get_at_home());
}

// #3905: an AbortSlew whose stops were lost leaves the home search running with no claim. A MoveAxis that then takes
// axis 0 must still know that the search drives axis 1: each stop of the MoveAxis stops both axes.
TEST_CASE("Celestron motion owner - a MoveAxis over a FindHome that AbortSlew could not stop stops both axes (#3905)",
          "[celestron][telescope][motion-owner][goto-safety][motion-limits]") {
    NexstarRig rig(300, kKnownModel);
    rig.st->hold_home.store(true);
    rig.driver->find_home();
    rig.lose_cancels = 1;
    rig.lose_rate_stops = 2;
    require_alpaca_error([&] { rig.driver->abort_slew(); }, alpacacore::AlpacaError::DriverException);
    REQUIRE(rig.lose_rate_stops.load() == 0);
    const int dec_stops = zero_rate_stops(*rig.st, 1);
    const auto cap = jog_capped(rig, 0);
    CHECK_FALSE(pulse_accepted(rig, 0));  // the home search drives Dec on
    REQUIRE(zero_rate_stops(*rig.st, 1) == dec_stops);
    SECTION("MoveAxis at rate 0") {
        rig.driver->move_axis(0, 0.0);
        CHECK(zero_rate_stops(*rig.st, 1) > dec_stops);
    }
    SECTION("the MoveAxis time limit") {
        CHECK(step_body_until(rig, cap, [&] {
            return slewing_error(*rig.driver).find("the longest allowed; the driver stopped it") != std::string::npos;
        }));
        CHECK(zero_rate_stops(*rig.st, 1) > dec_stops);
    }
}

// #3921: an AbortSlew whose stops got no answer leaves the GOTO or the MoveAxis running, and the driver sends the stops
// again. A MoveAxis ends those resends, so its own stop must stop both axes, or the other one moves on.
TEST_CASE("Celestron motion owner - a MoveAxis stop after an AbortSlew that failed stops both axes (#3921)",
          "[celestron][telescope][motion-owner][goto-safety]") {
    const bool jog = GENERATE(false, true);
    CAPTURE(jog);
    NexstarRig rig(300);
    if (jog) {
        rig.driver->move_axis(1, 0.5);
    } else {
        rig.st->goto_never_ends.store(true);
        rig.driver->slew_to_coordinates_async(5.5, 20.0);
        REQUIRE(wait_until([&] { return rig.st->goto_count.load() == 1; }, 5s));
    }
    rig.lose_cancels = 1;
    rig.lose_rate_stops = 2;
    require_alpaca_error([&] { rig.driver->abort_slew(); }, alpacacore::AlpacaError::DriverException);
    REQUIRE(rig.lose_rate_stops.load() == 0);
    const int dec_stops = zero_rate_stops(*rig.st, 1);
    if (!jog && GENERATE(false, true)) {
        rig.driver->move_axis(0, 0.5);
        CHECK_FALSE(pulse_accepted(rig, 0));  // the GOTO drives Dec on
        REQUIRE(zero_rate_stops(*rig.st, 1) == dec_stops);
    }
    rig.driver->move_axis(0, 0.0);
    CHECK(zero_rate_stops(*rig.st, 1) > dec_stops);
    CHECK(rig.st->cancel_goto_count.load() == 1);
}

// #3921: the GOTO of an older session runs on when the Disconnect, the next Connect and its resends all lose their
// stops. No command of the new session owns it, and it drives both axes, so a MoveAxis stop must stop both.
TEST_CASE("Celestron motion owner - a MoveAxis stop after the lost stops of a Connect stops both axes (#3921)",
          "[celestron][telescope][motion-owner][goto-safety]") {
    NexstarRig rig(200);
    lose_stops_across_reconnect(rig);
    REQUIRE(step_parked_until(rig, 2, [&] {  // the poll and the stop check
        return slewing_error(*rig.driver).find(alpacacore::util::kStopNotVerifiedText) != std::string::npos;
    }));
    rig.lose_cancels = 0;
    rig.lose_rate_stops = 0;
    const int cancels = rig.st->cancel_goto_count.load();
    const int dec_stops = zero_rate_stops(*rig.st, 1);
    REQUIRE_NOTHROW(rig.driver->move_axis(0, 0.0));
    CHECK(rig.st->cancel_goto_count.load() == cancels + 1);
    CHECK(zero_rate_stops(*rig.st, 1) > dec_stops);
    CHECK(slewing_error(*rig.driver).empty());
}

// #3921: a PulseGuide takes its axis, which would end the resends of a failed stop while the motion runs on.
TEST_CASE("Celestron motion owner - a PulseGuide waits for the resends of a failed stop (#3921)",
          "[celestron][telescope][pulseguide][motion-owner][goto-safety]") {
    const bool jog = GENERATE(false, true);
    CAPTURE(jog);
    NexstarRig rig(200);
    if (jog) {
        rig.driver->move_axis(1, 0.5);
        rig.lose_cancels = 1000;
        rig.lose_rate_stops = 1000;
        require_alpaca_error([&] { rig.driver->abort_slew(); }, alpacacore::AlpacaError::DriverException);
    } else {
        lose_stops_across_reconnect(rig);
    }
    const int cancels = rig.st->cancel_goto_count.load();
    require_alpaca_error([&] { rig.driver->pulse_guide(2, 100); }, alpacacore::AlpacaError::InvalidOperation);
    CHECK(rig.st->guide_command_count(0) == 0);
    rig.lose_cancels = 0;
    rig.lose_rate_stops = 0;
    const std::size_t waiters = jog ? 3 : 2;  // the poll, the stop check and the limit of the jog
    CHECK(step_parked_until(rig, waiters, [&] { return rig.st->cancel_goto_count.load() > cancels; }));
    CHECK(step_parked_until(rig, waiters, [&] { return pulse_accepted(rig, 2); }));  // the mount stands still
}

// #3921: the resends of a failed AbortSlew hold Slewing. The time limit of the MoveAxis stops the axis meanwhile, or
// after them: nothing moves then, so the site writes are accepted again.
TEST_CASE("Celestron motion owner - a MoveAxis limit after an AbortSlew that failed leaves nothing moving (#3921)",
          "[celestron][telescope][motion-owner][goto-safety][motion-limits]") {
    NexstarRig rig(300, kKnownModel);
    const auto cap = jog_capped(rig, 0);
    rig.lose_cancels = 1000;  // no stop of the AbortSlew or of its resends is complete
    require_alpaca_error([&] { rig.driver->abort_slew(); }, alpacacore::AlpacaError::DriverException);
    CHECK(alpacacore::test::error_code_of([&] { rig.driver->set_site_latitude(10.0); }) ==
          alpacacore::AlpacaError::InvalidOperation);
    REQUIRE(step_body_until(rig, cap, [&] {
        return slewing_error(*rig.driver).find("the longest allowed; the driver stopped it") != std::string::npos;
    }));
    CHECK_NOTHROW(rig.driver->set_site_latitude(10.0));
}

// #3921: a MoveAxis took axis 0 from a FindHome, which drives axis 1 on, and a slew or Park waits to replace both. The
// stop that ends the waiting command fails, and so do its resends, so only the limit of the MoveAxis is left. It must
// stop both axes, because nothing else watches the home search.
TEST_CASE(
    "Celestron motion owner - a failed stop of a waiting slew or Park keeps the watch on the older FindHome (#3921)",
    "[celestron][telescope][motion-owner][goto-safety][motion-limits]") {
    const bool unpark = GENERATE(true, false);
    CAPTURE(unpark);
    alpacacore::test::Latch body;
    NexstarRig rig(200, kKnownModel);
    const ReleaseOnExit release_body{body};
    rig.st->hold_home.store(true);
    rig.driver->find_home();
    const auto cap = jog_capped(rig, 0, 30s);
    hold_slew_bodies(rig, body);
    (unpark ? kPark : kSlewAsync)(*rig.driver);
    REQUIRE(body.wait_entered());
    rig.lose_cancels = 1000;
    rig.lose_rate_stops = 1000;
    if (unpark) {
        require_alpaca_error([&] { rig.driver->unpark(); }, alpacacore::AlpacaError::DriverException);
    } else {
        refuse_slew_bodies(rig);
        require_alpaca_error([&] { rig.driver->park(); }, alpacacore::AlpacaError::DriverException);
    }
    body.release();
    CHECK_FALSE(pulse_accepted(rig, 0));  // the home search drives Dec on
    // The poll, the limit and the stop check, so that the limit does not come before the resends gave up.
    REQUIRE(step_parked_until(rig, 3, [&] {
        return slewing_error(*rig.driver).find(alpacacore::util::kStopNotVerifiedText) != std::string::npos;
    }));
    rig.lose_cancels = 0;
    rig.lose_rate_stops = 0;
    const int dec_stops = zero_rate_stops(*rig.st, 1);
    CHECK(step_body_until(rig, cap, [&] {
        return slewing_error(*rig.driver).find("the longest allowed; the driver stopped it") != std::string::npos;
    }));
    CHECK(zero_rate_stops(*rig.st, 1) > dec_stops);
}

// #3905: a stop ends the pulse chain on its axis before it sends anything, so no guide command follows even when the
// mount does not answer the stop. IsPulseGuiding and the position the pulse was to reach end with the chain.
TEST_CASE("Celestron motion owner - a MoveAxis at rate 0 that fails still ends the pulse it cut short (#3905)",
          "[celestron][telescope][pulseguide][motion-owner]") {
    NexstarRig rig(300, kKnownModel);
    const double ra = rig.driver->get_right_ascension();
    rig.driver->pulse_guide(3, 7000);  // West: more than one guide command long
    REQUIRE(rig.driver->get_is_pulse_guiding());
    REQUIRE(rig.st->guide_command_count(0) == 1);
    rig.lose_rate_stops = 1;
    require_alpaca_error([&] { rig.driver->move_axis(0, 0.0); }, alpacacore::AlpacaError::DriverException);
    CHECK_FALSE(rig.driver->get_is_pulse_guiding());
    CHECK(rig.driver->get_right_ascension() == Catch::Approx(ra).margin(1e-6));
    step_virtual(rig.clock, 8s);
    CHECK(rig.st->guide_command_count(0) == 1);
}

// #2856, #3905: the stops the driver itself sends end the MoveAxis in the lease book, or the lease would later stop an
// axis that no MoveAxis moves.
TEST_CASE("Celestron motion owner - a stop the driver sends for a MoveAxis ends it in the lease book (#3905)",
          "[celestron][telescope][motion-owner][move-axis-lease]") {
    NexstarRig rig;
    auto& book = rig.driver->move_axis_leases();
    SECTION("a renewal whose time limit cannot start") {
        rig.driver->move_axis(0, 0.5);
        book.note_move_axis("client-1", 0, 0.5, std::chrono::steady_clock::now(), book.generation());
        cel::set_move_axis_cap_spawn_for_testing(*rig.driver, [](std::function<void()>) -> std::thread {
            throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
        });
        require_alpaca_error([&] { rig.driver->move_axis(0, 1.0); }, alpacacore::AlpacaError::DriverException);
        CHECK_FALSE(rig.driver->get_slewing());
    }
    SECTION("a stop of the axis that an older FindHome drives stops both axes") {
        rig.st->hold_home.store(true);
        rig.driver->find_home();
        rig.driver->move_axis(0, 0.5);
        book.note_move_axis("client-1", 0, 0.5, std::chrono::steady_clock::now(), book.generation());
        rig.driver->move_axis(1, 0.0);
    }
    CHECK_FALSE(book.move_axis_running());
}
