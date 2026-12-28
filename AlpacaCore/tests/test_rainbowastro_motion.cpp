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

// The Rainbow Astro RST/MC mount driver's motion safety against fake_rainbowastro_mount.h: the connect window, the
// pulse turn-off, the speed presets a stop must put back, the kept errors a new command clears, Tracking after a stop,
// the :Sr/:Sd ack, the GOTO landing gates, the guide rate and the actions. Every driver timer runs on a FakeTaskClock
// (decision 0005); the wire is real time (rainbowastro_rig.h).

#include <alpacacore/alpaca_errors.h>
#include <alpacacore/telescope_driver.h>
#include <alpacacore/util/findhome_sensor_search.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/util/motion_safety.h>
#include <alpacacore/util/serial_io.h>
#include <alpacacore/vendor/rainbowastro/rainbowastro_protocol_wrapper.h>
#include <alpacacore/vendor/rainbowastro/rainbowastro_telescope_driver.h>
#include <sys/socket.h>

#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstddef>
#include <functional>
#include <memory>
#include <mutex>
#include <numbers>
#include <string>
#include <string_view>
#include <thread>
#include <utility>
#include <vector>

#include "catch2_compat.h"
#include "driver_rig.h"
#include "fake_rainbowastro_mount.h"
#include "fake_task_clock.h"
#include "rainbowastro_rig.h"

namespace {

namespace AlpacaError = alpacacore::AlpacaError;
using alpacacore::TelescopeDriver;
using alpacacore::test::alpaca_error_message;
using alpacacore::test::error_code_of;
using alpacacore::test::FakeRainbowAstroMount;
using alpacacore::test::FakeRainbowAstroOptions;
using alpacacore::test::require_alpaca_error;
using alpacacore::test::rainbowastro_rig::index_of;
using alpacacore::test::rainbowastro_rig::kSidereal;
using alpacacore::test::rainbowastro_rig::kWireBound;
using alpacacore::test::rainbowastro_rig::mc_options;
using alpacacore::test::rainbowastro_rig::model_options;
using alpacacore::test::rainbowastro_rig::Rig;
using alpacacore::test::rainbowastro_rig::serial_options;
using alpacacore::test::rainbowastro_rig::throws;
using Axis = FakeRainbowAstroMount::Axis;
using AckMode = FakeRainbowAstroMount::AckMode;
namespace rainbow = alpacacore::vendor::rainbowastro;
using namespace std::chrono_literals;

// The send() under util::send_all(): fails the next `g_failing_sends` writes that carry `g_failing_command` with
// EHOSTUNREACH (a write failure with no hangup evidence: NoReply, not a lost link). A plain function, since the seam
// takes a function pointer.
std::atomic<int> g_failing_sends{0};
std::string g_failing_command;  // set before the seam is installed, read only while it is
ssize_t failing_send(int fd, const void* buf, std::size_t len, int flags) {
    const std::string_view bytes(static_cast<const char*>(buf), len);
    if (bytes.find(g_failing_command) != std::string_view::npos) {
        int left = g_failing_sends.load();
        while (left > 0) {
            if (g_failing_sends.compare_exchange_weak(left, left - 1)) {
                errno = EHOSTUNREACH;
                return -1;
            }
        }
    }
    return ::send(fd, buf, len, flags);
}

// The rig's current driver (a case may replace it before the connect).
TelescopeDriver& d_of(Rig& rig) { return rig.d(); }

// Installs failing_send() for `command` `times` times; removes it on exit.
class FailingSends {
public:
    FailingSends(std::string command, int times) {
        g_failing_command = std::move(command);
        g_failing_sends.store(times);
        alpacacore::util::send_syscall_for_testing().store(&failing_send);
    }
    ~FailingSends() {
        alpacacore::util::send_syscall_for_testing().store(nullptr);
        g_failing_sends.store(0);
    }
    FailingSends(const FailingSends&) = delete;
    FailingSends& operator=(const FailingSends&) = delete;
};

// Holds the connection task at its first log line ("run_connection_task: entry"), before it takes the driver's
// transition lock: Connecting reads true and no step of the connect has run. Built on CaseLogSink (driver_rig.h), which
// restores the sink and level in force before; messages go on to the previous sink when one is set. The state is
// shared with the sink, so a late log call never reads a dead latch.
class ConnectTaskLatch {
public:
    ConnectTaskLatch()
        : sink_(alpacacore::logging::LogLevel::Trace,
                [state = state_, previous = alpacacore::logging::get_log_sink()](
                    alpacacore::logging::LogLevel at, std::string_view component, std::string_view message) {
                    if (message.rfind("run_connection_task: entry connect=true", 0) == 0) {
                        std::unique_lock<std::mutex> lock(state->mutex);
                        state->entered = true;
                        state->cv.notify_all();
                        // Bounded, so a case that fails before release() still ends.
                        (void)state->cv.wait_for(lock, std::chrono::seconds(10), [&state] { return state->released; });
                    }
                    if (previous) {
                        previous(at, component, message);
                    }
                }) {}
    ~ConnectTaskLatch() { release(); }
    ConnectTaskLatch(const ConnectTaskLatch&) = delete;
    ConnectTaskLatch& operator=(const ConnectTaskLatch&) = delete;

    bool wait_entered(std::chrono::milliseconds bound) const {
        std::unique_lock<std::mutex> lock(state_->mutex);
        return state_->cv.wait_for(lock, bound, [this] { return state_->entered; });
    }
    void release() {
        const std::lock_guard<std::mutex> lock(state_->mutex);
        state_->released = true;
        state_->cv.notify_all();
    }

private:
    struct State {
        std::mutex mutex;
        std::condition_variable cv;
        bool entered = false;
        bool released = false;
    };
    std::shared_ptr<State> state_ = std::make_shared<State>();  // before sink_: the sink's lambda copies it
    alpacacore::test::CaseLogSink sink_;
};

}  // namespace

// ── The connect window ──────────────────────────────────────────────────────────────────────────────────────────

// Falsified by: rainbowastro_telescope_driver.cpp check_connected() letting a caller through while
// published_connected_ is false (the old holds-the-I/O-lock exemption): the client MoveAxis and PulseGuide below run
// while the connect has let go of the I/O lock to start the status poll, and would send :Me# and :RG#.
TEST_CASE("Rainbow Astro Telescope Driver - no client motion starts while the connect is starting the status poll",
          "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    Rig rig;
    TelescopeDriver& d = rig.d();
    std::atomic<bool> probed{false};
    int move_code = 0;
    int pulse_code = 0;
    int slewing_code = 0;
    rainbow::seams_for_testing(d).status_poll_spawn.set([&](std::function<void()> body) {
        if (!probed.exchange(true)) {
            // Another client's thread, inside the connect's unlocked window.
            std::thread client([&] {
                move_code = error_code_of([&] { d.move_axis(0, 20.0 * kSidereal); });
                pulse_code = error_code_of([&] { d.pulse_guide(2, 100); });
                slewing_code = error_code_of([&] { (void)d.get_slewing(); });
            });
            client.join();
        }
        return std::thread(std::move(body));
    });
    rig.connect();
    REQUIRE(probed.load());
    CHECK(move_code == AlpacaError::NotConnected);
    CHECK(pulse_code == AlpacaError::NotConnected);
    CHECK(slewing_code == AlpacaError::NotConnected);
    CHECK(rig.mount.count(":Me#") == 0);
    CHECK(rig.mount.count(":RG#") == 0);
    CHECK(rig.mount.count(":RC#") == 0);
    CHECK(rig.mount.jog_direction(Axis::Ra) == 0);
    CHECK_FALSE(d.get_slewing());
    CHECK(rig.mount.protocol_violations().empty());
}

// Falsified by: rainbowastro_telescope_driver.cpp set_connected() not honouring the Disconnect recorded against the
// connect task (consume_pending_disconnect()): the task would run the connect, which fails as cancelled.
TEST_CASE("Rainbow Astro Telescope Driver - a Disconnect before the connect task starts keeps the mount down",
          "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    ConnectTaskLatch latch;  // outlives the rig, whose destructor joins the connect task
    Rig rig;
    TelescopeDriver& d = rig.d();
    rainbow::set_status_poll_paused_for_testing(d, true);
    d.connect();
    REQUIRE(latch.wait_entered(std::chrono::seconds(5)));
    CHECK(d.get_connecting());
    // A synchronous Disconnect finds the connect task in flight and nothing connected: it records the Disconnect for
    // the task and returns at once.
    d.set_connected(false);
    CHECK_FALSE(d.get_connected());
    CHECK(d.get_connecting());
    latch.release();
    REQUIRE(alpacacore::test::wait_until([&] { return !d.get_connecting(); }));
    CHECK_FALSE(d.get_connected());
    CHECK(rig.mount.commands().empty());        // the task stayed down before its first exchange
    CHECK(d.get_last_connect_error().empty());  // it returned, not failed as a cancelled connect
    // The task used the recorded Disconnect: the next Connect connects.
    d.set_connected(true);
    CHECK(d.get_connected());
    CHECK(rig.mount.protocol_violations().empty());
}

// ── PulseGuide ──────────────────────────────────────────────────────────────────────────────────────────────────

// Falsified by: rainbowastro_telescope_driver.cpp run_pulse_body() sending the turn-off once and only logging a
// NoReply (the axis keeps moving with IsPulseGuiding false), or get_is_pulse_guiding() not raising pulse_error_.
TEST_CASE("Rainbow Astro Telescope Driver - a PulseGuide turn-off that does not go out is retried, then kept",
          "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    Rig rig;
    rig.mount.set_tracking(true);  // PulseGuide needs it
    TelescopeDriver& d = rig.d();
    rig.connect_paused();

    SECTION("one failed write: the retry stops the axis and the pulse ends cleanly") {
        FailingSends failing(":Qe#", 1);
        d.pulse_guide(2, 100);  // East: :Me#, ended by :Qe#
        REQUIRE(rig.sent(":Me#"));
        REQUIRE(rig.step_until([&] { return !d.get_is_pulse_guiding(); }, 50ms));
        CHECK(rig.sent_exactly(":Qe#", 1));  // the failed write never reached the mount
        CHECK(rig.mount.jog_direction(Axis::Ra) == 0);
    }
    SECTION("every try fails: IsPulseGuiding raises until the next command on the axis") {
        {
            FailingSends failing(":Qe#", 3);
            d.pulse_guide(2, 100);
            REQUIRE(rig.sent(":Me#"));
            REQUIRE(rig.step_until([&] { return throws([&] { return d.get_is_pulse_guiding(); }); }, 50ms));
        }
        const std::string text =
            alpaca_error_message([&] { (void)d.get_is_pulse_guiding(); }, AlpacaError::DriverException);
        CHECK(text.find("PulseGuide failed: the RA turn-off did not go out after 3 tries") == 0);
        CHECK(text.find("the axis may still be moving") != std::string::npos);
        CHECK(rig.mount.jog_direction(Axis::Ra) == 1);  // the mount is still moving: the error is not a lie
        CHECK(rig.mount.count(":Qe#") == 0);

        // A MoveAxis stop on the axis sends the stop the pulse owed and clears the error.
        d.move_axis(0, 0.0);
        REQUIRE(rig.sent(":Qe#"));
        CHECK(rig.mount.jog_direction(Axis::Ra) == 0);
        CHECK_FALSE(d.get_is_pulse_guiding());
    }
    CHECK(rig.mount.protocol_violations().empty());
}

// Falsified by: rainbowastro_telescope_driver.cpp get_is_pulse_guiding() reading only pulse_slot_ and not
// pulse_hold_: between the move going out and the pulse body's start, IsPulseGuiding would read false.
TEST_CASE("Rainbow Astro Telescope Driver - IsPulseGuiding is true from the moment PulseGuide sent the move",
          "[rainbowastro][telescope][unit]") {
    Rig rig;
    rig.mount.set_tracking(true);  // PulseGuide needs it
    TelescopeDriver& d = rig.d();
    rig.connect_paused();
    std::atomic<int> seen{-1};
    rainbow::seams_for_testing(d).motion.set([&](const char* where) {
        if (std::string_view(where) == "pulse_before_start") {
            seen.store(d.get_is_pulse_guiding() ? 1 : 0);
        }
    });
    d.pulse_guide(0, 200);
    rainbow::seams_for_testing(d).motion.set({});
    CHECK(seen.load() == 1);
    REQUIRE(rig.step_until([&] { return !d.get_is_pulse_guiding(); }, 50ms));
    CHECK(rig.mount.protocol_violations().empty());
}

// Falsified by: rainbowastro_telescope_driver.cpp pulse_guide() not putting back a CU0 a MoveAxis wrote and an
// AbortSlew left behind (the abort's stop check, which restores it, never verified): the pulse would run at the
// 0.3x jog speed.
TEST_CASE("Rainbow Astro Telescope Driver - a PulseGuide after an AbortSlew of a slow MoveAxis runs at the guide rate",
          "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    Rig rig;
    rig.mount.set_tracking(true);  // PulseGuide needs it
    TelescopeDriver& d = rig.d();
    rig.connect_paused();
    REQUIRE(rig.mount.preset(0) == Catch::Approx(0.8));

    d.move_axis(0, 0.3 * kSidereal);
    REQUIRE(rig.sent(":Me#"));
    REQUIRE(rig.sent_exactly(":Cu0=0.3#", 1));
    d.abort_slew();  // the stop check waits on the clock, which this case does not step
    REQUIRE(rig.sent(":Q#"));
    CHECK(rig.mount.count(":Cu0=0.8#") == 0);

    const std::size_t mark = rig.mount.commands().size();
    d.pulse_guide(2, 100);
    REQUIRE(rig.sent(":Me#", 2));  // the pulse's blind move, after the restore and the select
    const auto commands = rig.commands_from(mark);
    const int restore = index_of(commands, ":Cu0=0.8#");
    const int select = index_of(commands, ":RG#");
    REQUIRE(restore >= 0);
    CHECK(select > restore);
    CHECK(rig.mount.preset(0) == Catch::Approx(0.8));
    REQUIRE(rig.step_until([&] { return !d.get_is_pulse_guiding(); }, 50ms));
    CHECK(rig.sent_exactly(":Cu0=0.8#", 1));
    CHECK(rig.mount.protocol_violations().empty());
}

// Falsified by: rainbowastro_telescope_driver.cpp pulse_guide() sending :RG# when the CU0 restore failed (the pulse
// would run at the jog speed still in CU0).
TEST_CASE("Rainbow Astro Telescope Driver - a PulseGuide refuses when the guide preset cannot be put back",
          "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    Rig rig;
    rig.mount.set_tracking(true);  // PulseGuide needs it
    TelescopeDriver& d = rig.d();
    rig.connect_paused();
    d.move_axis(0, 0.3 * kSidereal);
    REQUIRE(rig.sent(":Me#"));
    d.abort_slew();
    REQUIRE(rig.sent(":Q#"));
    const int selects = rig.mount.count(":RG#");
    {
        FailingSends failing(":Cu0=0.8#", 1);
        const std::string text = alpaca_error_message([&] { d.pulse_guide(2, 100); }, AlpacaError::DriverException);
        CHECK(text.find("the guide speed preset the driver changed for a MoveAxis could not be put back") !=
              std::string::npos);
    }
    CHECK(rig.mount.count(":RG#") == selects);
    CHECK(rig.mount.preset(0) == Catch::Approx(0.3));
    CHECK_FALSE(d.get_is_pulse_guiding());
    // The next pulse puts it back.
    d.pulse_guide(2, 100);
    REQUIRE(rig.sent(":Me#", 2));  // the pulse's blind move, after the restore
    CHECK(rig.mount.preset(0) == Catch::Approx(0.8));
    REQUIRE(rig.step_until([&] { return !d.get_is_pulse_guiding(); }, 50ms));
    CHECK(rig.mount.protocol_violations().empty());
}

// ── Speed presets after a stop ──────────────────────────────────────────────────────────────────────────────────

// Falsified by: rainbowastro_telescope_driver.cpp run_stop_check() not calling restore_written_presets_locked() once
// the stop verified (AbortSlew), take_over_axes_locked() leaving a superseded jog's slot written (GOTO, Park),
// keep_move_axis_cap_outcome() not restoring it (the cap stop), or disconnect_locked() not restoring it (a clean
// Disconnect): in each, CU1 would keep the 3x a MoveAxis wrote.
TEST_CASE("Rainbow Astro Telescope Driver - every stop of a MoveAxis puts its speed preset back",
          "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(120));
    Rig rig;
    TelescopeDriver& d = rig.d();
    rig.mount.set_tracking(true);
    rig.connect();
    const auto jog = [&] {
        d.move_axis(0, 3.0 * kSidereal);
        REQUIRE(rig.sent(":Me#"));
        REQUIRE(rig.mount.preset(1) == Catch::Approx(3.0));
    };

    SECTION("AbortSlew, once the stop verified") {
        jog();
        rig.abort_slew_stepping();
        CHECK(rig.sent_exactly(":Cu1=0020#", 1));  // blind: wait for it before reading the preset
        CHECK(rig.mount.preset(1) == Catch::Approx(20.0));
    }
    SECTION("a GOTO that takes the axis over") {
        jog();
        const auto target = rig.meridian_target();
        d.slew_to_coordinates_async(target.first, target.second);
        REQUIRE(rig.step_until([&] { return !d.get_slewing(); }));
        CHECK(rig.mount.preset(1) == Catch::Approx(20.0));
        CHECK_FALSE(throws([&] { return d.get_slewing(); }));
    }
    SECTION("a Park that takes the axis over") {
        jog();
        d.park();
        REQUIRE(rig.step_until([&] { return d.get_at_park(); }));
        CHECK(rig.mount.preset(1) == Catch::Approx(20.0));
    }
    SECTION("the MoveAxis cap") {
        d.set_move_axis_time_limit(2s);
        jog();
        REQUIRE(rig.step_until([&] { return throws([&] { return d.get_slewing(); }); }, 250ms));
        CHECK(rig.mount.jog_direction(Axis::Ra) == 0);
        CHECK(rig.mount.preset(1) == Catch::Approx(20.0));
    }
    SECTION("a clean Disconnect") {
        jog();
        d.set_connected(false);
        CHECK(rig.sent_exactly(":Cu1=0020#", 1));  // blind: wait for it before reading the preset
        CHECK(rig.mount.preset(1) == Catch::Approx(20.0));
    }
    CHECK(rig.mount.protocol_violations().empty());
}

// Falsified by: rainbowastro_telescope_driver.cpp motion_owed_on_loss_locked() counting only jogs (no relink stop
// owed for the Park in flight at the loss): the mount would carry on to the park position with no host watching it.
TEST_CASE("Rainbow Astro Telescope Driver - a link lost during a Park owes :Q# at the next Connect",
          "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(120));
    Rig rig;
    TelescopeDriver& d = rig.d();
    rig.mount.set_position(std::fmod(rig.mount.motion().lst_hours() + 22.0, 24.0), -50.0);
    rig.connect();
    d.park();
    REQUIRE(rig.sent(":MA#"));
    REQUIRE(rig.step_until([&] { return rig.mount.goto_active(); }));

    REQUIRE(rig.mount.drop_link());
    REQUIRE(rig.step_until([&] { return !d.get_connected(); }, 250ms));
    REQUIRE(rig.mount.goto_active());

    const std::size_t mark = rig.mount.commands().size();
    rig.call_stepping([&] { d.set_connected(true); });
    REQUIRE(d.get_connected());
    const auto commands = rig.commands_from(mark);
    const int identity = index_of(commands, ":AV#");
    const int stop = index_of(commands, ":Q#");
    REQUIRE(identity >= 0);
    CHECK(stop > identity);
    CHECK(stop < index_of(commands, ":CU0#"));
    CHECK_FALSE(rig.mount.goto_active());
    CHECK_FALSE(d.get_at_park());
    CHECK(rig.mount.protocol_violations().empty());
}

// ── Kept errors ─────────────────────────────────────────────────────────────────────────────────────────────────

// Falsified by: rainbowastro_telescope_driver.cpp begin_motion_claim_locked() or start_jog_locked() leaving cap_error_
// set (clear_kept_errors_locked() without the caps): Slewing would raise the old cap text through the GOTO that
// follows and through a MoveAxis on the other axis.
TEST_CASE("Rainbow Astro Telescope Driver - a kept MoveAxis cap error ends at the next motion command",
          "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(120));
    Rig rig;
    TelescopeDriver& d = rig.d();
    rig.mount.set_tracking(true);
    rig.connect();
    d.set_move_axis_time_limit(2s);
    d.move_axis(0, 20.0 * kSidereal);
    REQUIRE(rig.sent(":Me#"));
    REQUIRE(rig.step_until([&] { return throws([&] { return d.get_slewing(); }); }, 250ms));
    CHECK(alpaca_error_message([&] { (void)d.get_slewing(); }, AlpacaError::DriverException).find("MoveAxis") !=
          std::string::npos);

    SECTION("a GOTO") {
        const auto target = rig.meridian_target();
        d.slew_to_coordinates_async(target.first, target.second);
        CHECK_FALSE(throws([&] { return d.get_slewing(); }));
        CHECK(d.get_slewing());
        REQUIRE(rig.step_until([&] { return !d.get_slewing(); }));
    }
    SECTION("a MoveAxis on the other axis") {
        d.move_axis(1, 20.0 * kSidereal);
        CHECK_FALSE(throws([&] { return d.get_slewing(); }));
        CHECK(d.get_slewing());
        d.move_axis(1, 0.0);
    }
    CHECK_FALSE(throws([&] { return d.get_slewing(); }));
    CHECK(rig.mount.protocol_violations().empty());
}

// ── Tracking after a stop ───────────────────────────────────────────────────────────────────────────────────────

// Falsified by: rainbowastro_telescope_driver.cpp abort_slew()'s idle branch or move_axis_stop_locked()'s idle path
// not calling keep_tracking_after_stop_locked(): a :Q# (or a per-axis stop) that drops tracking on an idle tracking
// mount would leave Tracking off.
TEST_CASE("Rainbow Astro Telescope Driver - a stop on an idle tracking mount keeps Tracking on",
          "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    Rig rig;
    TelescopeDriver& d = rig.d();
    rig.mount.set_tracking(true);
    rig.mount.set_global_stop_drops_tracking(true);
    rig.mount.set_axis_stop_drops_tracking(true);
    rig.connect_paused();
    REQUIRE(d.get_tracking());

    SECTION("AbortSlew") {
        d.abort_slew();
        REQUIRE(rig.sent(":Q#"));
        REQUIRE(rig.sent(":CtA#"));  // blind: written before AbortSlew returns, logged by the fake just after
        CHECK(rig.sent_exactly(":CtA#", 1));
        CHECK(rig.mount.tracking());
        CHECK(d.get_tracking());
        CHECK_FALSE(d.get_slewing());
    }
    SECTION("MoveAxis(axis, 0)") {
        d.move_axis(1, 0.0);
        REQUIRE(rig.sent(":Qn#"));
        REQUIRE(rig.sent(":CtA#"));
        CHECK(rig.sent_exactly(":CtA#", 1));
        CHECK(rig.mount.tracking());
        CHECK(d.get_tracking());
    }
    SECTION("a mount the stop left tracking gets no :CtA#") {
        rig.mount.set_global_stop_drops_tracking(false);
        d.abort_slew();
        REQUIRE(rig.sent(":Q#"));
        CHECK(rig.sent(":AT#", 1));
        CHECK(rig.mount.count(":CtA#") == 0);
    }
    SECTION("a :CtA# that does not go out is AbortSlew's error") {
        FailingSends failing(":CtA#", 1);
        const int code = error_code_of([&] { d.abort_slew(); });
        CHECK(code != 0);
        CHECK(rig.sent_exactly(":Q#", 1));
        CHECK_FALSE(rig.mount.tracking());
    }
    CHECK(rig.mount.protocol_violations().empty());
}

// ── GOTO dispatch and landing ───────────────────────────────────────────────────────────────────────────────────

// Falsified by: rainbowastro_telescope_driver.cpp send_motion_locked() treating a Refused or NoReply :Sr/:Sd as sent
// (the GOTO would go out to a target the mount never took), or the wrapper's send_with_ack_locked() not crediting a
// glued '1' (every GOTO would fail on a mount that glues its ack).
TEST_CASE("Rainbow Astro Telescope Driver - the :Sr/:Sd ack gates the GOTO on both transports",
          "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(120));
    const bool serial = GENERATE(false, true);
    CAPTURE(serial);
    Rig rig(serial ? serial_options() : FakeRainbowAstroOptions{});
    rig.mount.set_tracking(true);
    const auto target = rig.meridian_target();

    SECTION("missing: the GOTO fails before :MS# goes out") {
        rig.connect();
        TelescopeDriver& d = rig.d();
        rig.mount.set_ack_mode(AckMode::Missing, 1);
        const std::string text = alpaca_error_message([&] { d.slew_to_coordinates_async(target.first, target.second); },
                                                      AlpacaError::DriverException);
        CHECK(text == "SlewToCoordinatesAsync: the mount did not acknowledge the target");
        CHECK(rig.mount.count(":MS#") == 0);
        CHECK_FALSE(d.get_slewing());
    }
    SECTION("a lone 0: the mount refused the target") {
        rig.connect();
        TelescopeDriver& d = rig.d();
        rig.mount.set_ack_mode(AckMode::Zero, 1);
        const std::string text = alpaca_error_message([&] { d.slew_to_coordinates_async(target.first, target.second); },
                                                      AlpacaError::DriverException);
        CHECK(text == "SlewToCoordinatesAsync: the mount refused the target");
        CHECK(rig.mount.count(":MS#") == 0);
        CHECK_FALSE(d.get_slewing());
    }
    SECTION("glued to the next frame the mount sends: the GOTO goes out and lands") {
        // The :Sr ack waits in the fake until its next frame, an alignment event written as soon as the :Sr arrived;
        // the driver's ack wait is widened to 1 s so the real-time hand-off cannot miss it.
        rig.replace_driver(rig.mount.connection_info(1000));
        rig.connect();
        rig.mount.set_ack_mode(AckMode::Glued, 1);
        std::thread client([&] { d_of(rig).slew_to_coordinates_async(target.first, target.second); });
        REQUIRE(rig.sent(":Sr"));
        rig.mount.inject(":CM00#", FakeRainbowAstroMount::When::Now);
        client.join();
        REQUIRE(rig.sent(":MS#"));
        REQUIRE(rig.step_until([&] { return !d_of(rig).get_slewing(); }));
        CHECK(d_of(rig).get_declination() == Catch::Approx(target.second).margin(10.0 / 3600.0));
    }
    CHECK(rig.mount.protocol_violations().empty());
}

// Falsified by: rainbowastro_telescope_driver.cpp goto_tick() returning Land on GotoEnd::Done without the LandingGate
// position reads (an MM0 on a mount stopped short would land the GOTO with no error).
TEST_CASE("Rainbow Astro Telescope Driver - an MM0 short of the target is a kept far miss",
          "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(120));
    Rig rig;
    TelescopeDriver& d = rig.d();
    rig.mount.set_tracking(true);
    rig.connect();
    const auto target = rig.meridian_target(-10.0);
    d.slew_to_coordinates_async(target.first, target.second);
    REQUIRE(rig.step_until([&] { return rig.clock.now().time_since_epoch() >= 1s; }));
    REQUIRE(rig.mount.goto_active());
    rig.mount.end_goto_with('0');

    REQUIRE(rig.step_until([&] { return throws([&] { return d.get_slewing(); }); }));
    const std::string text = alpaca_error_message([&] { (void)d.get_slewing(); }, AlpacaError::DriverException);
    CHECK(text.find("SlewToCoordinatesAsync failed: the mount landed ") == 0);
    CHECK(text.find(" arcmin from the target") != std::string::npos);
    CHECK(rig.mount.protocol_violations().empty());
}

// #4147: a landing is judged by its distance on the sky. 60 arcsec of it at Dec -89 is 3438 arcsec of RA angle, and
// near the zenith a large azimuth difference is a short distance.
// Falsified by: util::landing_miss_arcsec() returning axis_movement_arcsec().
TEST_CASE("Rainbow Astro Telescope Driver - a landing near the pole or the zenith is judged on the sky (#4147)",
          "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(120));
    Rig rig;
    TelescopeDriver& d = rig.d();
    rig.mount.set_position(std::fmod(rig.mount.motion().lst_hours() + 22.0, 24.0), 0.0);  // far from each target
    // Ends the GOTO, with the mount at this position.
    const auto end_at = [&](double ra, double dec) {
        REQUIRE(rig.step_until([&] { return rig.clock.now().time_since_epoch() >= 1s; }));
        REQUIRE(rig.mount.goto_active());
        rig.mount.end_goto_with('0');
        rig.mount.set_position(ra, dec);
    };
    bool lands = true;
    SECTION("a GOTO") {
        const double dec = GENERATE(-45.0, -89.0);
        const double miss_arcsec = GENERATE(60.0, 700.0);
        CAPTURE(dec, miss_arcsec);
        lands = miss_arcsec < 600.0;
        rig.mount.set_tracking(true);
        rig.connect();
        const auto target = rig.meridian_target(dec);
        d.slew_to_coordinates_async(target.first, target.second);
        const double offset_hours = miss_arcsec / 3600.0 / 15.0 / std::cos(dec * std::numbers::pi / 180.0);
        end_at(std::fmod(target.first + offset_hours, 24.0), dec);
    }
    SECTION("an Alt/Az GOTO 0.1 degree from the zenith that ends 509 arcsec away, at another azimuth") {
        rig.mount.set_tracking(false);
        rig.connect();
        d.slew_to_alt_az_async(89.9, 90.0);
        end_at(rig.mount.motion().lst_hours(), d.get_site_latitude() - 0.1);
    }
    std::string failure;
    REQUIRE(rig.step_until([&] {
        try {
            return !d.get_slewing();
        } catch (const alpacacore::AlpacaException& ex) {
            failure = ex.what();
            return true;
        }
    }));
    CAPTURE(failure);
    CHECK(failure.empty() == lands);
    if (!lands) CHECK(failure.find("the mount landed 11.") != std::string::npos);
    CHECK(rig.mount.protocol_violations().empty());
}

// Falsified by: rainbowastro_telescope_driver.cpp note_frame_published_locked() setting cl_ended on a CL0 with no CL1
// before it (the cl_seen gate): the CL0 a slow-starting GOTO reads at first would end it where it stands.
TEST_CASE("Rainbow Astro Telescope Driver - a CL0 before the GOTO has started does not end it",
          "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(120));
    Rig rig;
    TelescopeDriver& d = rig.d();
    rig.mount.set_tracking(true);
    rig.mount.set_goto_start_delay(2s);
    rig.connect();
    const auto target = rig.meridian_target();
    d.slew_to_coordinates_async(target.first, target.second);
    REQUIRE(rig.sent(":MS#"));
    REQUIRE(rig.step_until([&] { return !d.get_slewing(); }));
    CHECK_FALSE(throws([&] { return d.get_slewing(); }));
    CHECK(d.get_right_ascension() == Catch::Approx(target.first).margin(10.0 / 3600.0));
    CHECK(d.get_declination() == Catch::Approx(target.second).margin(10.0 / 3600.0));
    CHECK(rig.mount.count(":Q#") == 0);
    CHECK(rig.mount.protocol_violations().empty());
}

// Falsified by: rainbowastro_telescope_driver.cpp goto_tick()'s start check returning StopAndFail for a mount that
// stands still on the target (a GOTO to where the mount already is sends no MM and never reads CL1).
TEST_CASE("Rainbow Astro Telescope Driver - a GOTO to where the mount already is lands without MM or CL1",
          "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(120));
    Rig rig;
    TelescopeDriver& d = rig.d();
    rig.mount.set_tracking(true);
    rig.mount.set_zero_length_goto_silent(true);
    // A position the :Sr/:Sd formats carry exactly (whole 0.1 h, whole degrees), so the target is where it stands.
    const double ra = std::fmod(std::round(rig.mount.motion().lst_hours() * 10.0) / 10.0 + 23.0, 24.0);
    const double dec = -50.0;
    rig.mount.set_position(ra, dec);
    rig.connect();
    const auto started = rig.clock.now();
    d.slew_to_coordinates_async(ra, dec);
    REQUIRE(rig.sent(":MS#"));
    REQUIRE(rig.step_until([&] { return !d.get_slewing(); }));
    CHECK(rig.clock.now() - started >= 3s);  // past the start grace: no event ended it
    CHECK_FALSE(throws([&] { return d.get_slewing(); }));
    CHECK(rig.mount.count(":Q#") == 0);
    CHECK(rig.mount.protocol_violations().empty());
}

// ── Rates ───────────────────────────────────────────────────────────────────────────────────────────────────────

// Falsified by: rainbowastro_telescope_driver.cpp finish_connect_locked() setting axis_rate_range_ from a fixed 1500x
// instead of the :CU3# preset read at connect.
TEST_CASE("Rainbow Astro Telescope Driver - the MoveAxis range follows the mount's own CU3 preset",
          "[rainbowastro][telescope][unit]") {
    Rig rig;
    TelescopeDriver& d = rig.d();
    rig.mount.set_preset(3, 2000.0);
    rig.connect_paused();
    const auto rates = d.get_axis_rate_ranges(0);
    REQUIRE(rates.size() == 1);
    CHECK(rates[0].first == Catch::Approx(0.1 * kSidereal));
    CHECK(rates[0].second == Catch::Approx(2000.0 * kSidereal));

    d.move_axis(0, 2000.0 * kSidereal);  // the preset as it is: no write
    REQUIRE(rig.sent(":Me#"));
    CHECK(rig.mount.preset_writes().empty());
    d.move_axis(0, 0.0);
    d.move_axis(0, 1600.0 * kSidereal);  // over the default 1500x, under this mount's 2000x
    REQUIRE(rig.sent(":Me#", 2));
    d.move_axis(0, 0.0);
    require_alpaca_error([&] { d.move_axis(0, 2100.0 * kSidereal); }, AlpacaError::InvalidValue);
    CHECK(rig.mount.preset(3) == Catch::Approx(2000.0));
    CHECK(rig.mount.protocol_violations().empty());
}

// Falsified by: rainbowastro_telescope_driver.cpp make_command_limits() bounding the guide rate at 1.0x of the vendor's
// 15"/s (1.0x ASCOM sidereal, 15.041"/s, would be refused with InvalidValue).
TEST_CASE("Rainbow Astro Telescope Driver - a 1.0x guide rate in ASCOM sidereal units is accepted",
          "[rainbowastro][telescope][unit]") {
    Rig rig;
    TelescopeDriver& d = rig.d();
    rig.connect_paused();
    d.set_guide_rate_right_ascension(15.0411 / 3600.0);  // 1.0x as the Celestron and SynScan drivers count it
    CHECK(rig.sent_exactly(":Cu0=1.0#", 1));
    CHECK(rig.mount.preset(0) == Catch::Approx(1.0));
    d.set_guide_rate_declination(0.5 * 15.0 / 3600.0);
    CHECK(rig.sent_exactly(":Cu0=0.5#", 1));
    const std::string text = alpaca_error_message([&] { d.set_guide_rate_right_ascension(1.1 * 15.0411 / 3600.0); },
                                                  AlpacaError::InvalidValue);
    CHECK(text == "GuideRate must be from 0.1x to 1.0x sidereal (0.000417 to 0.00418 deg/s)");
    CHECK(rig.mount.protocol_violations().empty());
}

// ── Actions ─────────────────────────────────────────────────────────────────────────────────────────────────────

// Falsified by: rainbowastro_telescope_driver.cpp action() answering "home_switch_search" for an MC model, or
// format_motion_safety() called with PierSideSource::HaModel while the :CY#/:CG3# reading is held
// (pier_side_mechanical_locked() ignored).
TEST_CASE("Rainbow Astro Telescope Driver - the findhomeissensorsearch and motionsafety actions while connected",
          "[rainbowastro][telescope][unit]") {
    namespace util = alpacacore::util;
    SECTION("RST-135") {
        Rig rig;
        TelescopeDriver& d = rig.d();
        CHECK(d.get_supported_actions().empty());
        CHECK_FALSE(d.can_action("motionsafety"));
        require_alpaca_error([&] { (void)d.action("motionsafety", ""); }, AlpacaError::NotConnected);
        require_alpaca_error([&] { (void)d.action("findhomeissensorsearch", ""); }, AlpacaError::NotConnected);
        rig.connect_paused();
        const auto actions = d.get_supported_actions();
        CHECK(actions == std::vector<std::string>{"findhomeissensorsearch", "motionsafety"});
        CHECK(d.can_action("FindHomeIsSensorSearch"));
        CHECK(d.action("findhomeissensorsearch", "") ==
              util::format_findhome_sensor_search(true, util::kFindHomeSwitchSearch, "RST-135"));
        CHECK(d.action("MotionSafety", "") ==
              util::format_motion_safety(true, util::PierSideSource::Mechanical, false));
        require_alpaca_error([&] { (void)d.action("nosuchaction", ""); }, AlpacaError::ActionNotImplemented);
        CHECK_FALSE(d.can_action("nosuchaction"));
    }
    SECTION("MC500GE") {
        Rig rig(mc_options(), model_options(rainbow::Model::Mc500Ge));
        rig.connect_paused();
        CHECK(rig.d().action("findhomeissensorsearch", "") ==
              util::format_findhome_sensor_search(false, util::kFindHomeNotSupported, "MC500GE"));
        CHECK(rig.d().action("motionsafety", "") ==
              util::format_motion_safety(true, util::PierSideSource::Mechanical, false));
    }
}

// SideOfPier is the hour-angle prediction while :CG3# is unread, so the action must not claim "mechanical" then; once
// the slow tier reads :CG3# the axis reading is back and so is "mechanical". Unknown (no site either) is ha_model too.
// Falsified by: rainbowastro_telescope_driver.cpp action() answering PierSideSource::Mechanical in every state (the
// pier_side_mechanical_locked() choice removed), or pier_side_mechanical_locked() testing only dec_axis_offset_ (the
// :CY# angle a landing dropped ignored).
TEST_CASE("Rainbow Astro Telescope Driver - motionsafety reads ha_model while the pier side is predicted",
          "[rainbowastro][telescope][unit][goto-safety]") {
    namespace util = alpacacore::util;
    const std::string ha_model = util::format_motion_safety(true, util::PierSideSource::HaModel, false);
    const std::string mechanical = util::format_motion_safety(true, util::PierSideSource::Mechanical, false);
    SECTION(":CG3# silent at the connect, then read in the slow tier") {
        Rig rig;
        rig.mount.go_silent(":CG3#", 1);
        rig.connect_paused();
        CHECK(rig.d().get_side_of_pier() != -1);  // predicted from the hour angle
        CHECK(rig.d().action("motionsafety", "") == ha_model);
        rig.poll(5);
        CHECK(rig.mount.count(":CG3#") == 2);
        CHECK(rig.d().action("motionsafety", "") == mechanical);
    }
    SECTION(":CY# silent at the connect, then read in the slow tier") {
        Rig rig;
        rig.mount.go_silent(":CY#", 1);
        rig.connect_paused();
        CHECK(rig.d().action("motionsafety", "") == ha_model);
        rig.poll(5);
        CHECK(rig.d().action("motionsafety", "") == mechanical);
    }
    SECTION("unknown: no :CG3# and no site") {
        Rig rig;
        rig.mount.go_silent(":CG3#");
        rig.mount.go_silent(":Gt#");
        rig.connect_paused();
        REQUIRE(rig.d().get_side_of_pier() == -1);
        CHECK(rig.d().action("motionsafety", "") == ha_model);
    }
}
