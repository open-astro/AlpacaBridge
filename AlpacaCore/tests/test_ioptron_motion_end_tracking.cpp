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

// Issues #4017 and #4032: what Tracking reads after the stop of a GOTO or a jog, after a blocking slew that failed, and
// a PulseGuide while the check of a stop runs.

#include <alpacacore/telescope_driver.h>
#include <alpacacore/vendor/ioptron/ioptron_protocol_wrapper.h>
#include <alpacacore/vendor/ioptron/ioptron_telescope_driver.h>

#include <atomic>
#include <cerrno>
#include <chrono>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>

#include "catch2_compat.h"
#include "driver_rig.h"
#include "fake_ioptron_mount.h"
#include "send_fault_guard.h"

namespace {

using namespace std::chrono_literals;
using alpacacore::AlpacaException;
using alpacacore::test::advance_polling;
using alpacacore::test::require_alpaca_error;
using alpacacore::test::run_stepping_clock;
using alpacacore::test::step_until;
using alpacacore::test::wait_until;
namespace io = alpacacore::vendor::ioptron;

// A 0025 (no settle gate) with Tracking on: a GOTO reads status 2 until land(), and :Q# leaves tracking off (#2000).
struct Rig {
    Rig() : mount("0025", /*landing_ra_error_arcsec=*/0.0) {
        REQUIRE(mount.ok());
        mount.set_goto_tracks_off(true);
        mount.set_position(0.0, -80.0);
        io::ConnectionInfo info;
        info.type = io::ConnectionType::Network;
        info.host = "127.0.0.1";
        info.tcp_port = mount.port();
        driver = io::create_ioptron_telescope_with_site(0, info, std::nullopt, std::nullopt, std::nullopt,
                                                        /*sync_time_on_connect=*/false, clock);
        driver->set_connected(true);
        REQUIRE(driver->get_connected());
        wait_for_ioptron_connect_parked(clock);
    }
    ~Rig() { driver->set_connected(false); }

    void set_tracking(bool on) {
        driver->set_tracking(on);
        advance_polling(clock, 3s);  // past the read-back window of the write
    }
    // An async slew the poll has seen moving.
    void start_goto(bool alt_az) {
        set_tracking(!alt_az);
        if (alt_az) {
            driver->slew_to_alt_az_async(80.0, 120.0);
        } else {
            driver->slew_to_coordinates_async(6.0, -80.0);
        }
        REQUIRE(wait_until([&] { return mount.count(":MS1#") == 1; }));
        advance_polling(clock, 3s);
        REQUIRE(driver->get_slewing());
        untracks = mount.count(":ST0#");
    }
    // The next async slews wait for the gate before their :MS1#.
    void hold_slews(alpacacore::test::Latch& gate) {
        io::seams_for_testing(*driver).slew_spawn.set([&gate](std::function<void()> body) {
            return std::thread([&gate, body = std::move(body)] {
                gate.block();
                body();
            });
        });
    }
    void jog() { driver->move_axis(0, driver->get_axis_rate_range(0).second); }
    // The scripted :ST1#/:ST0# set the status; on a real mount the GOTO moves on.
    void stop_jog_in_goto() {
        driver->move_axis(0, 0.0);
        mount.set_system_status(2);
        advance_polling(clock, 3s);
    }
    void land() {
        mount.set_system_status(1);
        advance_polling(clock, 1s);
    }
    std::string slewing_error() {
        try {
            (void)driver->get_slewing();
            return {};
        } catch (const AlpacaException& e) {
            return e.what();
        }
    }
    bool stop_check_ends() {
        return step_until(clock, [&] { return !slewing_error().empty() || !driver->get_slewing(); }, {.limit = 10s});
    }
    // The blocking slew, which fails.
    void failing_slew(const std::function<void()>& slew) {
        std::string message;
        try {
            if (const auto error = run_stepping_clock(clock, slew)) std::rethrow_exception(error);
        } catch (const AlpacaException& e) {
            message = e.what();
        }
        CAPTURE(message);
        REQUIRE_FALSE(message.empty());
    }

    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeIoptronMount mount;
    std::unique_ptr<alpacacore::TelescopeDriver> driver;
    int untracks = 0;  // :ST0# sent before the jog
};

}  // namespace

TEST_CASE("iOptron MoveAxis - a jog that began during an equatorial GOTO ends with Tracking on",
          "[ioptron][telescope][unit][fake][motion-end-tracking]") {
    const std::string how = GENERATE("MoveAxis 0", "AbortSlew", "time limit");
    CAPTURE(how);
    Rig rig;
    rig.start_goto(/*alt_az=*/false);
    rig.jog();
    rig.land();
    if (how == "MoveAxis 0") {
        rig.driver->move_axis(0, 0.0);
    } else if (how == "AbortSlew") {
        rig.driver->abort_slew();
    } else {
        REQUIRE(step_until(rig.clock, [&] { return !rig.slewing_error().empty(); }, {.limit = 70s}));
    }
    CHECK(rig.mount.count(":ST0#") == rig.untracks);
    advance_polling(rig.clock, 5s);
    CHECK(rig.driver->get_tracking());
}

TEST_CASE("iOptron MoveAxis - a jog that began during an Alt/Az slew ends with Tracking off",
          "[ioptron][telescope][unit][fake][motion-end-tracking]") {
    Rig rig;
    rig.start_goto(/*alt_az=*/true);
    rig.jog();
    rig.land();
    rig.driver->move_axis(0, 0.0);
    CHECK(rig.mount.count(":ST0#") > rig.untracks);
    advance_polling(rig.clock, 5s);
    CHECK_FALSE(rig.driver->get_tracking());
}

TEST_CASE("iOptron MoveAxis - a second jog during the same GOTO ends as the GOTO does",
          "[ioptron][telescope][unit][fake][motion-end-tracking]") {
    const bool alt_az = GENERATE(false, true);
    CAPTURE(alt_az);
    Rig rig;
    rig.start_goto(alt_az);
    rig.jog();
    rig.stop_jog_in_goto();
    rig.jog();
    rig.land();
    rig.driver->move_axis(0, 0.0);
    advance_polling(rig.clock, 5s);
    CHECK(rig.driver->get_tracking() == !alt_az);
    CHECK((rig.mount.count(":ST0#") == rig.untracks) == !alt_az);
}

TEST_CASE("iOptron MoveAxis - the client's Tracking write during the GOTO holds after a jog",
          "[ioptron][telescope][unit][fake][motion-end-tracking]") {
    const bool alt_az = GENERATE(false, true);
    CAPTURE(alt_az);
    Rig rig;
    rig.start_goto(alt_az);
    rig.driver->set_tracking(alt_az);  // the opposite of how the GOTO ends
    rig.mount.set_system_status(2);
    advance_polling(rig.clock, 3s);
    rig.jog();
    rig.land();
    rig.driver->move_axis(0, 0.0);
    advance_polling(rig.clock, 5s);
    CHECK(rig.driver->get_tracking() == alt_az);
}

TEST_CASE("iOptron blocking slew - one that timed out turns Tracking on again after its stop",
          "[ioptron][telescope][unit][fake][motion-end-tracking][goto-safety]") {
    Rig rig;
    rig.set_tracking(true);
    rig.failing_slew([&] { rig.driver->slew_to_coordinates(6.0, -80.0); });
    CHECK(rig.mount.count(":Q#") == 1);
    CHECK(rig.stop_check_ends());
    CHECK(rig.driver->get_tracking());
    advance_polling(rig.clock, 5s);
    CHECK(rig.driver->get_tracking());
    CHECK(rig.slewing_error() == "");
    CHECK_NOTHROW(rig.driver->slew_to_coordinates_async(6.5, -80.0));
}

TEST_CASE("iOptron blocking slew - one that timed out keeps Tracking off for an Alt/Az slew and after Tracking=false",
          "[ioptron][telescope][unit][fake][motion-end-tracking][goto-safety]") {
    const std::string slew = GENERATE("Alt/Az", "Alt/Az, Tracking=true", "equatorial, Tracking=false");
    CAPTURE(slew);
    Rig rig;
    const bool alt_az = slew.starts_with("Alt/Az");
    const bool tracking = slew == "Alt/Az, Tracking=true";
    rig.set_tracking(!alt_az);
    // The client's write lands while the GOTO moves, which it does not end.
    std::atomic<bool> written{slew == "Alt/Az"};
    auto call = alpacacore::test::async_on_clock(rig.clock, [&] {
        try {
            alt_az ? rig.driver->slew_to_alt_az(80.0, 120.0) : rig.driver->slew_to_coordinates(6.0, -80.0);
        } catch (const AlpacaException& e) {
            return std::string(e.what());
        }
        return std::string();
    });
    if (!written) {
        rig.driver->set_tracking(tracking);
        rig.mount.set_system_status(2);
    }
    REQUIRE(step_until(rig.clock, [&] { return call.wait_for(0s) == std::future_status::ready; }, {.limit = 310s}));
    CHECK(call.get().find("timed out") != std::string::npos);
    CHECK(rig.stop_check_ends());
    advance_polling(rig.clock, 5s);
    CHECK(rig.driver->get_tracking() == tracking);
}

// The status read stopped too early, so the poll has ended the GOTO: the mount still moves and the stop ends it.
TEST_CASE("iOptron blocking slew - one whose landing cannot be confirmed turns Tracking on again",
          "[ioptron][telescope][unit][fake][motion-end-tracking][goto-safety]") {
    Rig rig;
    rig.set_tracking(true);
    rig.mount.set_goto_tracks_off(false);  // the GOTO reads status 1 at once
    rig.mount.set_landing_ra_error(300.0);
    rig.mount.set_position_drift_per_read(200.0);
    rig.mount.set_status_on_command(":Q#", 0);
    rig.mount.set_status_on_command(":ST1#", 1);
    rig.mount.set_on_command([&](const std::string& command) {
        if (command == ":Q#") rig.mount.set_position_drift_per_read(0.0);
    });
    const int restores = rig.mount.count(":ST1#");
    rig.failing_slew([&] { rig.driver->slew_to_coordinates(6.0, -80.0); });
    CHECK(rig.stop_check_ends());
    CHECK(rig.mount.count(":ST1#") == restores + 1);
    advance_polling(rig.clock, 5s);
    CHECK(rig.driver->get_tracking());
}

// The mount may have stopped at a limit: the driver leaves its Tracking alone, as after an async far miss.
TEST_CASE("iOptron blocking slew - a far miss writes no Tracking",
          "[ioptron][telescope][unit][fake][motion-end-tracking][goto-safety]") {
    Rig rig;
    rig.set_tracking(true);
    rig.mount.set_landing_ra_error(9000.0);
    rig.mount.set_status_on_command(":MS1#", 0);
    rig.mount.set_goto_tracks_off(false);
    const int restores = rig.mount.count(":ST1#");
    rig.failing_slew([&] { rig.driver->slew_to_coordinates(6.0, -80.0); });
    CHECK(rig.stop_check_ends());
    advance_polling(rig.clock, 5s);
    CHECK(rig.mount.count(":ST1#") == restores);
    CHECK_FALSE(rig.driver->get_tracking());
}

TEST_CASE("iOptron blocking slew - a stop that could not be sent is sent again before Tracking comes back",
          "[ioptron][telescope][unit][fake][motion-end-tracking][goto-safety]") {
    Rig rig;
    rig.set_tracking(true);
    alpacacore::test::SendFaultGuard<io::iOptronProtocolWrapper> fault(
        EHOSTUNREACH, [&](const std::string& command) { return command == ":Q#" && fault.failed() == 0; });
    fault.arm();
    rig.failing_slew([&] { rig.driver->slew_to_coordinates(6.0, -80.0); });
    CHECK(rig.mount.count(":Q#") == 0);
    CHECK(rig.driver->get_slewing());
    CHECK(rig.stop_check_ends());
    CHECK(rig.mount.count(":Q#") == 1);
    advance_polling(rig.clock, 5s);
    CHECK(rig.driver->get_tracking());
}

// Firmware that reads status 2 during a pulse (#843): the check would take the pulse for motion and stop it.
TEST_CASE("iOptron PulseGuide - refused while the check of a stop runs, accepted once it ended",
          "[ioptron][telescope][unit][fake][motion-end-tracking][goto-safety]") {
    Rig rig;
    rig.set_tracking(true);
    rig.driver->abort_slew();
    require_alpaca_error([&] { rig.driver->pulse_guide(0, 3000); }, alpacacore::AlpacaError::InvalidOperation);
    CHECK(rig.mount.count(":Z") == 0);
    REQUIRE(rig.stop_check_ends());
    const int stops = rig.mount.count(":Q#");
    REQUIRE_NOTHROW(rig.driver->pulse_guide(0, 3000));
    rig.mount.set_system_status(2);
    advance_polling(rig.clock, 2s);
    CHECK(rig.mount.count(":Z") == 1);
    CHECK(rig.mount.count(":Q#") == stops);
    CHECK_FALSE(rig.driver->get_slewing());
}

TEST_CASE("iOptron PulseGuide - accepted after a stop check that ended with an error",
          "[ioptron][telescope][unit][fake][motion-end-tracking][goto-safety]") {
    const bool no_thread = GENERATE(false, true);
    CAPTURE(no_thread);
    Rig rig;
    rig.set_tracking(true);
    if (no_thread) {
        io::seams_for_testing(*rig.driver).stop_verify_spawn.set([](std::function<void()>) -> std::thread {
            throw std::runtime_error("no thread");
        });
    } else {
        rig.mount.set_position_drift_per_read(400.0);  // never at rest
    }
    rig.driver->abort_slew();
    REQUIRE(step_until(rig.clock, [&] { return !rig.slewing_error().empty(); }, {.limit = 10s}));
    CHECK_NOTHROW(rig.driver->pulse_guide(0, 100));
    CHECK(rig.mount.count(":Z") == 1);
}

// A Park or FindHome replaces the GOTO, and its stop leaves Tracking alone (#2000).
TEST_CASE("iOptron AbortSlew - a Park or FindHome during the GOTO gets no Tracking command, also after a MoveAxis 0",
          "[ioptron][telescope][unit][fake][motion-end-tracking]") {
    const bool park = GENERATE(false, true);
    const bool stop_axis = GENERATE(false, true);
    CAPTURE(park, stop_axis);
    Rig rig;
    rig.start_goto(/*alt_az=*/false);
    park ? rig.driver->park() : rig.driver->find_home();
    if (stop_axis) rig.stop_jog_in_goto();
    const int restores = rig.mount.count(":ST1#");
    rig.driver->abort_slew();
    advance_polling(rig.clock, 5s);
    CHECK(rig.mount.count(":ST1#") == restores);
    CHECK(rig.mount.count(":ST0#") == rig.untracks);
}

// The MoveAxis ends the slew before its :MS1# went out, so no GOTO turns Tracking on. An Unpark or a Park that runs
// makes the status read a motion (2), which is not that GOTO's.
TEST_CASE("iOptron AbortSlew - an Alt/Az slew that a MoveAxis ended before its GOTO leaves Tracking off",
          "[ioptron][telescope][unit][fake][motion-end-tracking]") {
    const std::string other = GENERATE("nothing", "Unpark before", "Unpark after", "Park before", "FindHome before");
    const bool jog = GENERATE(false, true);
    CAPTURE(other, jog);
    Rig rig;
    rig.set_tracking(false);
    if (other == "Park before") rig.driver->park();
    if (other == "FindHome before") rig.driver->find_home();
    if (other.ends_with(" before") && other != "Unpark before") {
        rig.mount.set_system_status(2);
        advance_polling(rig.clock, 3s);
    }
    alpacacore::test::Latch gate;
    rig.hold_slews(gate);
    rig.driver->slew_to_alt_az_async(80.0, 120.0);
    REQUIRE(gate.wait_entered());
    if (other == "Unpark before") rig.driver->unpark();
    if (jog) rig.jog();
    rig.driver->move_axis(0, 0.0);
    if (other == "Unpark after") rig.driver->unpark();
    gate.release();
    rig.driver->abort_slew();
    CHECK(rig.mount.count(":MS1#") == 0);
    CHECK(rig.mount.count(":ST1#") == 0);
    advance_polling(rig.clock, 5s);
    CHECK_FALSE(rig.driver->get_tracking());
}

// A GOTO that has ended is not the motion that a later AbortSlew stops.
TEST_CASE("iOptron AbortSlew - a GOTO that ended gets no Tracking command from a later AbortSlew",
          "[ioptron][telescope][unit][fake][motion-end-tracking]") {
    const std::string end = GENERATE("landed", "landed under a MoveAxis 0", "landed after a refused slew", "stopped",
                                     "stopped far from the target", "stopped in a disconnect");
    CAPTURE(end);
    Rig rig;
    if (end == "stopped far from the target") rig.mount.set_landing_ra_error(9000.0);
    rig.start_goto(/*alt_az=*/false);
    if (end == "landed under a MoveAxis 0") rig.stop_jog_in_goto();
    if (end == "landed after a refused slew") {
        rig.mount.set_reject_goto(true);
        rig.driver->slew_to_coordinates_async(7.0, -80.0);
        REQUIRE(step_until(rig.clock, [&] { return !rig.slewing_error().empty(); }, {.limit = 10s}));
        rig.land();
        advance_polling(rig.clock, 3s);
    } else if (end.starts_with("landed")) {
        rig.land();
        REQUIRE(step_until(rig.clock, [&] { return !rig.driver->get_slewing(); }, {.limit = 20s}));
    } else if (end == "stopped far from the target") {
        rig.mount.set_system_status(0);
        REQUIRE(step_until(rig.clock, [&] { return !rig.slewing_error().empty(); }, {.limit = 20s}));
    } else if (end == "stopped") {
        rig.driver->abort_slew();
        advance_polling(rig.clock, 1s);  // a status shows the mount at rest
    } else {
        rig.driver->set_connected(false);
        rig.driver->set_connected(true);
        wait_for_ioptron_connect_parked(rig.clock);
    }
    const int restores = rig.mount.count(":ST1#");
    const int untracks = rig.mount.count(":ST0#");
    rig.driver->abort_slew();
    CHECK(rig.mount.count(":ST1#") == restores);
    CHECK(rig.mount.count(":ST0#") == untracks);
}

TEST_CASE("iOptron Unpark - clears the stored Slewing error while a GOTO runs on under a MoveAxis",
          "[ioptron][telescope][unit][fake][motion-end-tracking]") {
    Rig rig;
    rig.start_goto(/*alt_az=*/false);
    rig.jog();
    REQUIRE(step_until(rig.clock, [&] { return !rig.slewing_error().empty(); }, {.limit = 70s}));
    rig.mount.set_system_status(2);  // the GOTO moves on after the :ST1# of the time limit
    advance_polling(rig.clock, 1s);
    rig.driver->unpark();
    CHECK(rig.slewing_error() == "");
    advance_polling(rig.clock, 5s);
    CHECK(rig.slewing_error() == "");
}

// Issue #4032: what Tracking is after each stop, whatever came between the GOTO and that stop. The firmware leaves the
// mount untracked at a :Q# (#2000), or keeps its Tracking.
TEST_CASE("iOptron Tracking after a stop - it is what the motion leaves, whatever came before the stop",
          "[ioptron][telescope][unit][fake][motion-end-tracking]") {
    const bool alt_az = GENERATE(false, true);
    const std::string stop = GENERATE("AbortSlew", "MoveAxis 0");
    const bool firmware_keeps_tracking = GENERATE(false, true);
    const std::string before = GENERATE(
        "nothing", "MoveAxis 0", "a jog", "a jog and its MoveAxis 0", "Unpark", "MoveAxis 0 and Unpark",
        "the client's Tracking write", "MoveAxis 0 and the client's Tracking write", "a refused equatorial slew",
        "a refused Alt/Az slew", "a refused equatorial slew and a jog", "the deadline", "the deadline and a jog",
        "the deadline and an Unpark", "the deadline and the client's Tracking write", "a blocking timeout");
    CAPTURE(alt_az, before, stop, firmware_keeps_tracking);
    const auto contains = [&](const char* text) { return before.find(text) != std::string::npos; };
    const bool stopped = contains("deadline") || contains("timeout") || stop == "AbortSlew";
    if (firmware_keeps_tracking && !stopped) return;  // no :Q#
    Rig rig;
    const bool written = contains("Tracking write");
    const bool tracking = alt_az == written;  // the client writes the opposite of how the GOTO ends
    const auto send_stop = [&] { stop == "AbortSlew" ? rig.driver->abort_slew() : rig.driver->move_axis(0, 0.0); };
    // On a real mount the GOTO moves on after a tracking command.
    const auto goto_moves_on = [&] {
        rig.mount.set_system_status(2);
        advance_polling(rig.clock, 3s);
    };
    const auto keep_at_stop = [&](bool on) {
        if (firmware_keeps_tracking) rig.mount.set_status_on_command(":Q#", on ? 1 : 0);
    };
    keep_at_stop(!alt_az);

    if (before == "a blocking timeout") {
        rig.set_tracking(!alt_az);
        bool failed = false;
        REQUIRE_FALSE(run_stepping_clock(rig.clock, [&] {
            try {
                alt_az ? rig.driver->slew_to_alt_az(80.0, 120.0) : rig.driver->slew_to_coordinates(6.0, -80.0);
            } catch (const AlpacaException&) {
                failed = true;
                send_stop();
            }
        }));
        REQUIRE(failed);
    } else {
        rig.start_goto(alt_az);
        if (contains("deadline")) {
            REQUIRE(step_until(rig.clock, [&] { return rig.mount.count(":Q#") == 1; }, {.limit = 310s}));
        }
        if (contains("refused")) {
            rig.mount.set_reject_goto(true);
            contains("Alt/Az") ? rig.driver->slew_to_alt_az_async(70.0, 120.0)
                               : rig.driver->slew_to_coordinates_async(7.0, -80.0);
            REQUIRE(step_until(rig.clock, [&] { return !rig.slewing_error().empty(); }, {.limit = 10s}));
        }
        if (contains("a jog")) rig.jog();
        if (contains("MoveAxis 0")) rig.stop_jog_in_goto();
        if (contains("Unpark")) rig.driver->unpark();
        if (written) {
            rig.driver->set_tracking(tracking);
            keep_at_stop(tracking);
            if (!contains("deadline")) goto_moves_on();
        }
        send_stop();
    }
    if (!stopped) {
        goto_moves_on();
        rig.land();
    }
    advance_polling(rig.clock, 5s);
    CHECK(rig.driver->get_tracking() == tracking);
}

// Firmware that reads status 2 during a pulse (#843) hides Tracking. No :MS1# went out, so the client's Tracking stays.
TEST_CASE("iOptron Tracking after a stop - a pulse that reads as a slew does not hide the client's Tracking",
          "[ioptron][telescope][unit][fake][motion-end-tracking]") {
    const std::string slew = GENERATE("none", "equatorial", "Alt/Az");
    const bool jog = GENERATE(false, true);
    const std::string stop = GENERATE("AbortSlew", "MoveAxis 0");
    CAPTURE(slew, jog, stop);
    Rig rig;
    rig.set_tracking(true);
    rig.driver->pulse_guide(0, 9000);
    rig.mount.set_system_status(2);
    advance_polling(rig.clock, 1s);
    alpacacore::test::Latch gate;
    rig.hold_slews(gate);
    if (slew == "equatorial") rig.driver->slew_to_coordinates_async(6.0, -80.0);
    if (slew == "Alt/Az") rig.driver->slew_to_alt_az_async(80.0, 120.0);
    if (slew != "none") REQUIRE(gate.wait_entered());
    jog ? rig.jog() : rig.driver->move_axis(0, 0.0);  // ends the slew before its :MS1#
    gate.release();
    const int untracks = rig.mount.count(":ST0#");
    stop == "AbortSlew" ? rig.driver->abort_slew() : rig.driver->move_axis(0, 0.0);
    CHECK(rig.mount.count(":MS1#") == 0);
    CHECK(rig.mount.count(":ST0#") == untracks);
    rig.mount.set_system_status(1);  // the pulse ended, and no :ST0# went out
    advance_polling(rig.clock, 10s);
    CHECK(rig.driver->get_tracking());
}

TEST_CASE("iOptron AbortSlew - a Tracking restore that could not be sent goes out once the stop is verified",
          "[ioptron][telescope][unit][fake][motion-end-tracking]") {
    Rig rig;
    rig.start_goto(/*alt_az=*/false);
    alpacacore::test::SendFaultGuard<io::iOptronProtocolWrapper> fault(
        EHOSTUNREACH, [&](const std::string& command) { return command == ":ST1#" && fault.failed() == 0; });
    fault.arm();
    CHECK_THROWS_AS(rig.driver->abort_slew(), AlpacaException);
    CHECK(rig.stop_check_ends());
    advance_polling(rig.clock, 5s);
    CHECK(fault.failed() == 1);
    CHECK(rig.driver->get_tracking());
}

// Firmware that leaves the mount untracked at a :Q#: the one that the check sends again undoes the first :ST1#.
TEST_CASE("iOptron AbortSlew - a stop that is sent again restores Tracking after it",
          "[ioptron][telescope][unit][fake][motion-end-tracking]") {
    Rig rig;
    rig.mount.ignore_stops(1);
    rig.start_goto(/*alt_az=*/false);
    rig.driver->abort_slew();
    rig.mount.set_on_command([&](const std::string& command) {
        if (command == ":Q#") rig.mount.set_system_status(0);
    });
    CHECK(rig.stop_check_ends());
    advance_polling(rig.clock, 5s);
    CHECK(rig.mount.count(":Q#") == 2);
    CHECK(rig.driver->get_tracking());
}

// The mount may have taken the Alt/Az GOTO, and that request needs Tracking off, whatever the first GOTO leaves.
TEST_CASE("iOptron AbortSlew - an Alt/Az slew with no reply during an equatorial GOTO leaves Tracking off",
          "[ioptron][telescope][unit][fake][motion-end-tracking]") {
    Rig rig;
    rig.mount.ignore_stops(1);  // the driver's own stop, so the mount still moves at the AbortSlew
    rig.start_goto(/*alt_az=*/false);
    rig.mount.set_goto_reply("", /*moves=*/false);
    rig.driver->slew_to_alt_az_async(80.0, 120.0);
    REQUIRE(wait_until([&] { return !rig.slewing_error().empty(); }));
    const int restores = rig.mount.count(":ST1#");
    rig.driver->abort_slew();
    advance_polling(rig.clock, 5s);
    CHECK(rig.mount.count(":ST1#") == restores);
    CHECK_FALSE(rig.driver->get_tracking());
}

TEST_CASE("iOptron Unpark - one that ends the check of a deadline stop restores Tracking",
          "[ioptron][telescope][unit][fake][motion-end-tracking]") {
    Rig rig;
    rig.start_goto(/*alt_az=*/false);
    REQUIRE(step_until(rig.clock, [&] { return rig.mount.count(":Q#") == 1; }, {.limit = 310s}));
    rig.driver->unpark();
    advance_polling(rig.clock, 5s);
    CHECK(rig.driver->get_tracking());
}

TEST_CASE("iOptron Tracking - a write while the check of a deadline stop runs is not sent again",
          "[ioptron][telescope][unit][fake][motion-end-tracking]") {
    Rig rig;
    rig.start_goto(/*alt_az=*/false);
    const int restores = rig.mount.count(":ST1#");
    REQUIRE(step_until(rig.clock, [&] { return rig.mount.count(":Q#") == 1; }, {.limit = 310s}));
    rig.driver->set_tracking(true);
    for (int i = 0; i < 20; ++i) advance_polling(rig.clock, 250ms);  // the check reads and ends
    CHECK(rig.mount.count(":ST1#") == restores + 1);
    CHECK(rig.driver->get_tracking());
}

// The Alt/Az GOTO runs on under the jog, and the equatorial one never went out.
TEST_CASE("iOptron MoveAxis - a jog that ends an equatorial slew before its GOTO keeps what the Alt/Az GOTO leaves",
          "[ioptron][telescope][unit][fake][motion-end-tracking]") {
    Rig rig;
    rig.start_goto(/*alt_az=*/true);
    alpacacore::test::Latch gate;
    rig.hold_slews(gate);
    rig.driver->slew_to_coordinates_async(6.0, -80.0);
    REQUIRE(gate.wait_entered());
    const int restores = rig.mount.count(":ST1#");
    rig.jog();
    gate.release();
    rig.driver->abort_slew();
    advance_polling(rig.clock, 5s);
    CHECK(rig.mount.count(":ST1#") == restores);
    CHECK_FALSE(rig.driver->get_tracking());
}

// A refused slew stopped the jog, or the hand controller parked the mount: that jog owes no Tracking any more.
TEST_CASE("iOptron MoveAxis - a jog that something else ended sends no Tracking command later",
          "[ioptron][telescope][unit][fake][motion-end-tracking]") {
    const std::string end = GENERATE("a refused slew", "parked, MoveAxis 0", "parked, AbortSlew");
    CAPTURE(end);
    Rig rig;
    rig.set_tracking(true);
    rig.jog();
    if (end == "a refused slew") {
        rig.mount.set_reject_goto(true);
        rig.driver->slew_to_coordinates_async(6.0, -80.0);
        REQUIRE(step_until(rig.clock, [&] { return !rig.slewing_error().empty(); }, {.limit = 10s}));
    } else {
        rig.mount.set_system_status(6);
        advance_polling(rig.clock, 1s);
        require_alpaca_error(
            [&] { end == "parked, AbortSlew" ? rig.driver->abort_slew() : rig.driver->move_axis(0, 0.0); },
            alpacacore::AlpacaError::InvalidWhileParked);
    }
    rig.mount.set_system_status(0);  // the hand controller
    advance_polling(rig.clock, 3s);
    const int restores = rig.mount.count(":ST");
    rig.driver->move_axis(0, 0.0);
    CHECK(rig.mount.count(":ST") == restores);
}

// The first status after the Park can still be the old one, which reads tracking.
TEST_CASE("iOptron MoveAxis - a jog during a Park does not turn Tracking on",
          "[ioptron][telescope][unit][fake][motion-end-tracking]") {
    Rig rig;
    rig.set_tracking(true);
    const int restores = rig.mount.count(":ST1#");
    rig.driver->park();
    advance_polling(rig.clock, 250ms);
    rig.mount.set_system_status(2);
    advance_polling(rig.clock, 1s);
    rig.jog();
    rig.driver->move_axis(0, 0.0);
    CHECK(rig.mount.count(":ST1#") == restores);
}

TEST_CASE("iOptron AbortSlew - a status that read stopped too early does not change the Tracking that the stop leaves",
          "[ioptron][telescope][unit][fake][motion-end-tracking]") {
    Rig rig;
    rig.mount.set_landing_ra_error(5000.0);
    rig.mount.set_position_drift_per_read(400.0);
    rig.start_goto(/*alt_az=*/false);
    rig.mount.set_system_status(0);
    advance_polling(rig.clock, 250ms);
    REQUIRE(rig.driver->get_slewing());
    rig.stop_jog_in_goto();
    rig.driver->abort_slew();
    CHECK(rig.driver->get_tracking());
}

// The mount came to rest untracked, for example at a limit. A jog right after it, before the next status, returns to
// the Tracking that the mount had then, not to what the GOTO would leave.
TEST_CASE("iOptron MoveAxis - a jog after a GOTO that came to rest untracked leaves Tracking off",
          "[ioptron][telescope][unit][fake][motion-end-tracking]") {
    const std::string end = GENERATE("on the target", "far from the target", "far from the target, not yet confirmed");
    const std::string stop = GENERATE("AbortSlew", "MoveAxis 0");
    CAPTURE(end, stop);
    Rig rig;
    if (end != "on the target") rig.mount.set_landing_ra_error(9000.0);
    rig.start_goto(/*alt_az=*/false);
    const int restores = rig.mount.count(":ST1#");
    rig.mount.set_system_status(0);
    if (end == "on the target") {
        REQUIRE(step_until(rig.clock, [&] { return !rig.driver->get_slewing(); }, {.limit = 20s}));
    } else if (end == "far from the target") {
        REQUIRE(step_until(rig.clock, [&] { return !rig.slewing_error().empty(); }, {.limit = 20s}));
    } else {
        advance_polling(rig.clock, 250ms);
        REQUIRE(rig.driver->get_slewing());
    }
    REQUIRE_FALSE(rig.driver->get_tracking());
    rig.jog();
    stop == "AbortSlew" ? rig.driver->abort_slew() : rig.driver->move_axis(0, 0.0);
    advance_polling(rig.clock, 5s);
    CHECK(rig.mount.count(":ST1#") == restores);
    CHECK_FALSE(rig.driver->get_tracking());
}

TEST_CASE("iOptron MoveAxis - a jog on a GOTO that read stopped too early and moves again ends with Tracking on",
          "[ioptron][telescope][unit][fake][motion-end-tracking]") {
    const std::string stop = GENERATE("AbortSlew", "MoveAxis 0");
    CAPTURE(stop);
    Rig rig;
    rig.mount.set_landing_ra_error(9000.0);
    rig.start_goto(/*alt_az=*/false);
    rig.mount.set_system_status(0);
    advance_polling(rig.clock, 250ms);
    rig.mount.set_system_status(2);
    advance_polling(rig.clock, 250ms);
    REQUIRE(rig.driver->get_slewing());
    rig.jog();
    stop == "AbortSlew" ? rig.driver->abort_slew() : rig.driver->move_axis(0, 0.0);
    advance_polling(rig.clock, 5s);
    CHECK(rig.driver->get_tracking());
}

// A stop check that ends without its restore owes nothing once the mount is at rest: the mount can have stopped at a
// limit, or the hand controller can have set Tracking, a long time before the next command.
TEST_CASE("iOptron Tracking after a stop - a check that ended without its restore sends nothing later",
          "[ioptron][telescope][unit][fake][motion-end-tracking]") {
    const std::string check = GENERATE("ended by a refused slew", "ended by a refused Alt/Az slew", "never verified",
                                       "no thread", "its Tracking command failed");
    const std::string next =
        GENERATE("MoveAxis 0", "AbortSlew", "Unpark", "a jog and MoveAxis 0", "a jog and AbortSlew");
    CAPTURE(check, next);
    Rig rig;
    const bool alt_az = check == "ended by a refused Alt/Az slew";
    if (check == "never verified") rig.mount.set_position_drift_per_read(400.0);  // never at rest
    // The mount tracks after the stop, so the driver accepts the equatorial slew.
    if (check == "ended by a refused slew") rig.mount.set_status_on_command(":Q#", 1);
    if (check == "no thread") {
        io::seams_for_testing(*rig.driver).stop_verify_spawn.set([](const std::function<void()>&) -> std::thread {
            throw std::runtime_error("no thread");
        });
    }
    rig.start_goto(alt_az);
    alpacacore::test::SendFaultGuard<io::iOptronProtocolWrapper> fault(
        EHOSTUNREACH, [&](const std::string& command) { return command == ":ST1#" && fault.failed() == 0; });
    if (check == "its Tracking command failed") fault.arm();
    REQUIRE(step_until(rig.clock, [&] { return rig.mount.count(":Q#") == 1; }, {.limit = 310s}));
    if (check.starts_with("ended by")) {
        rig.mount.set_reject_goto(true);
        alt_az ? rig.driver->slew_to_alt_az_async(70.0, 120.0) : rig.driver->slew_to_coordinates_async(7.0, -80.0);
        REQUIRE(step_until(rig.clock, [&] { return rig.slewing_error().find("rejected") != std::string::npos; },
                           {.limit = 10s}));
    } else if (check == "never verified") {
        REQUIRE(step_until(rig.clock,
                           [&] { return rig.slewing_error().find("still reports motion") != std::string::npos; },
                           {.limit = 10s}));
    } else if (check == "its Tracking command failed") {
        REQUIRE(step_until(rig.clock, [&] { return fault.failed() == 1; }, {.limit = 10s}));
    }
    advance_polling(rig.clock, 10s);
    rig.mount.set_position_drift_per_read(0.0);
    rig.mount.set_status_on_command(":Q#", alt_az ? 1 : 0);
    rig.mount.set_system_status(alt_az ? 1 : 0);  // the hand controller, or a limit
    advance_polling(rig.clock, 10s);
    REQUIRE(rig.driver->get_tracking() == alt_az);
    const int sent = rig.mount.count(":ST");
    if (next.starts_with("a jog")) rig.jog();
    if (next == "Unpark") {
        rig.driver->unpark();
    } else {
        next.ends_with("AbortSlew") ? rig.driver->abort_slew() : rig.driver->move_axis(0, 0.0);
    }
    advance_polling(rig.clock, 5s);
    CHECK(rig.driver->get_tracking() == alt_az);
    if (!next.starts_with("a jog")) CHECK(rig.mount.count(":ST") == sent);
}

TEST_CASE("iOptron Tracking after a stop - a slew that comes as the check verifies the stop gets no Tracking command",
          "[ioptron][telescope][unit][fake][motion-end-tracking]") {
    alpacacore::test::Latch gate;
    std::atomic<bool> slewed{false};
    Rig rig;  // after what its hook uses
    rig.start_goto(/*alt_az=*/false);
    io::seams_for_testing(*rig.driver).stop_verified.set([&] {
        rig.hold_slews(gate);  // the claim is taken, the :MS1# not sent
        rig.driver->slew_to_alt_az_async(70.0, 120.0);
        slewed = true;
    });
    const int restores = rig.mount.count(":ST1#");
    REQUIRE(step_until(rig.clock, [&] { return slewed.load(); }, {.limit = 320s}));  // the 300 s limit stops the GOTO
    advance_polling(rig.clock, 2s);
    CHECK(rig.mount.count(":ST1#") == restores);  // the new slew needs Tracking off
    gate.release();
    CHECK(step_until(rig.clock, [&] { return rig.mount.count(":MS1#") == 2; }, {.limit = 10s}));
    io::seams_for_testing(*rig.driver).stop_verified.set(nullptr);
}

// The next MoveAxis tries again (test_ioptron_mutation_t1.cpp). AbortSlew does so only while a GOTO still moves.
TEST_CASE("iOptron Tracking after a stop - a MoveAxis 0 that could not restore it leaves it to the next MoveAxis",
          "[ioptron][telescope][unit][fake][motion-end-tracking]") {
    const std::string next = GENERATE("MoveAxis 0", "AbortSlew", "Unpark", "AbortSlew in a GOTO");
    CAPTURE(next);
    Rig rig;
    const bool in_goto = next == "AbortSlew in a GOTO";
    in_goto ? rig.start_goto(/*alt_az=*/false) : rig.set_tracking(true);
    rig.jog();
    alpacacore::test::SendFaultGuard<io::iOptronProtocolWrapper> fault(
        EHOSTUNREACH, [&](const std::string& command) { return command == ":ST1#" && fault.failed() == 0; });
    fault.arm();
    CHECK_THROWS_AS(rig.driver->move_axis(0, 0.0), AlpacaException);
    if (!in_goto) rig.mount.set_system_status(0);  // the hand controller, or a limit
    advance_polling(rig.clock, 10s);
    const int sent = rig.mount.count(":ST");
    if (next == "Unpark") {
        rig.driver->unpark();
    } else {
        next == "MoveAxis 0" ? rig.driver->move_axis(0, 0.0) : rig.driver->abort_slew();
    }
    const bool restored = next == "MoveAxis 0" || in_goto;
    CHECK(rig.mount.count(":ST") == sent + (restored ? 1 : 0));
    advance_polling(rig.clock, 5s);
    CHECK(rig.driver->get_tracking() == restored);
    if (next == "AbortSlew") {
        rig.driver->move_axis(0, 0.0);  // the AbortSlew ended that restore
        CHECK(rig.mount.count(":ST") == sent);
    }
}
