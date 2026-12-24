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

// Issues #4017 and #4032: what Tracking reads after a jog that began during a GOTO, after an AbortSlew that follows
// one, and after a blocking slew that failed, and a PulseGuide while the check of a stop runs.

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
    void jog() { driver->move_axis(0, driver->get_axis_rate_range(0).second); }
    // The scripted :ST1#/:ST0# set the status; on a real mount the GOTO moves on.
    void stop_jog_in_goto(int axis = 0) {
        driver->move_axis(axis, 0.0);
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

// Issue #4032: the GOTO runs on under a MoveAxis, so the stop ends that GOTO as it does with no MoveAxis.
TEST_CASE("iOptron AbortSlew - a MoveAxis during the GOTO does not change the Tracking that the stop leaves",
          "[ioptron][telescope][unit][fake][motion-end-tracking]") {
    const bool alt_az = GENERATE(false, true);
    const int axis = GENERATE(0, 1);
    const std::string how = GENERATE("no MoveAxis", "MoveAxis 0", "a jog", "a jog and its MoveAxis 0");
    CAPTURE(alt_az, axis, how);
    Rig rig;
    rig.start_goto(alt_az);
    if (how.starts_with("a jog")) rig.driver->move_axis(axis, rig.driver->get_axis_rate_range(axis).second);
    if (how.ends_with("MoveAxis 0")) rig.stop_jog_in_goto(axis);
    rig.driver->abort_slew();
    advance_polling(rig.clock, 5s);
    CHECK(rig.driver->get_tracking() == !alt_az);
    if (alt_az) {
        CHECK_NOTHROW(rig.driver->slew_to_alt_az_async(70.0, 120.0));
    } else {
        CHECK_NOTHROW(rig.driver->slew_to_coordinates_async(6.5, -80.0));
    }
}

TEST_CASE("iOptron AbortSlew - the client's Tracking write during the GOTO holds after a MoveAxis 0",
          "[ioptron][telescope][unit][fake][motion-end-tracking]") {
    const bool alt_az = GENERATE(false, true);
    const bool write_first = GENERATE(false, true);
    CAPTURE(alt_az, write_first);
    Rig rig;
    rig.start_goto(alt_az);
    if (!write_first) rig.stop_jog_in_goto();
    rig.driver->set_tracking(alt_az);  // the opposite of how the GOTO ends
    rig.mount.set_system_status(2);
    advance_polling(rig.clock, 3s);
    if (write_first) rig.stop_jog_in_goto();
    rig.driver->abort_slew();
    advance_polling(rig.clock, 5s);
    CHECK(rig.driver->get_tracking() == alt_az);
}

// Unpark on a mount that is not parked ends no GOTO, also not one under a MoveAxis.
TEST_CASE("iOptron AbortSlew - an Unpark during the GOTO does not change the Tracking that the stop leaves",
          "[ioptron][telescope][unit][fake][motion-end-tracking]") {
    const bool alt_az = GENERATE(false, true);
    const bool stop_axis = GENERATE(false, true);
    CAPTURE(alt_az, stop_axis);
    Rig rig;
    rig.start_goto(alt_az);
    if (stop_axis) rig.stop_jog_in_goto();
    rig.driver->unpark();
    advance_polling(rig.clock, 3s);
    rig.driver->abort_slew();
    advance_polling(rig.clock, 5s);
    CHECK(rig.driver->get_tracking() == !alt_az);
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
    io::seams_for_testing(*rig.driver).slew_spawn.set([&gate](std::function<void()> body) {
        return std::thread([&gate, body = std::move(body)] {
            gate.block();
            body();
        });
    });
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

// The mount refuses the second GOTO and runs the first one on, which the driver no longer follows.
TEST_CASE("iOptron AbortSlew - a refused second slew does not change the Tracking that the stop leaves",
          "[ioptron][telescope][unit][fake][motion-end-tracking]") {
    const std::string then = GENERATE("AbortSlew", "MoveAxis 0", "a jog", "Unpark");
    CAPTURE(then);
    Rig rig;
    rig.start_goto(/*alt_az=*/false);
    rig.mount.set_reject_goto(true);
    rig.driver->slew_to_coordinates_async(7.0, -80.0);
    REQUIRE(step_until(rig.clock, [&] { return !rig.slewing_error().empty(); }, {.limit = 10s}));
    if (then == "MoveAxis 0") rig.stop_jog_in_goto();
    if (then == "a jog") rig.jog();
    if (then == "Unpark") rig.driver->unpark();
    rig.driver->abort_slew();
    advance_polling(rig.clock, 5s);
    CHECK(rig.driver->get_tracking());
}

// A GOTO that has ended is not the motion that a later AbortSlew stops.
TEST_CASE("iOptron AbortSlew - a GOTO that ended gets no Tracking command from a later AbortSlew",
          "[ioptron][telescope][unit][fake][motion-end-tracking]") {
    const std::string end = GENERATE("landed", "landed under a MoveAxis 0", "landed after a refused slew", "stopped",
                                     "stopped in a disconnect");
    CAPTURE(end);
    Rig rig;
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
    } else if (end == "stopped") {
        rig.driver->abort_slew();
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
