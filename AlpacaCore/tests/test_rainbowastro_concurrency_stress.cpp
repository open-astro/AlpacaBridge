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

// Connect/disconnect/operate concurrency stress for the Rainbow Astro RST/MC telescope driver, run under the
// ThreadSanitizer suite (ci-gates.instructions.md). The driver connects over the mount's WiFi endpoint to a loopback
// FakeRainbowAstroMount (fake_rainbowastro_mount.h) on the real clock: the stateful fake answers the identity, the
// status poll, the '1' acks of :Sr/:Sd and every motion command, and moves its position over time, so a GOTO, a
// MoveAxis, a pulse and the host-side park really run. The driver's background work is its util::AsyncOperation slots
// (connection, status poll, motion body, the two pulse slots, the MoveAxis cap, the stop check and the clock re-sync),
// and those are what the cases below keep running against connect, disconnect and destruction. Operations racing a
// disconnect, a park or another motion are EXPECTED to throw; what must never happen is a crash, a hang, a TSan
// report or an exception code outside the guard's set.

#include <alpacacore/alpaca_errors.h>
#include <alpacacore/telescope_driver.h>
#include <alpacacore/vendor/rainbowastro/rainbowastro_protocol_wrapper.h>
#include <alpacacore/vendor/rainbowastro/rainbowastro_telescope_driver.h>

#include <chrono>
#include <cmath>
#include <memory>
#include <string>

#include "catch2_compat.h"
#include "concurrency_stress.h"
#include "driver_rig.h"
#include "fake_rainbowastro_mount.h"
#include "telescope_settle_time_stress.h"

using alpacacore::AlpacaDriver;

namespace {

namespace ra = alpacacore::vendor::rainbowastro;
using alpacacore::test::FakeRainbowAstroMount;

// The reply timeout of every driver here: far above the fake's sub-millisecond loopback replies and its 2 ms ack
// latency, so only a reply the fake really withholds times out, even under ThreadSanitizer.
constexpr int kResponseTimeoutMs = 250;

// A mount on the real clock with the fake ConformU motion (6.25 degrees/s GOTO, the made-up Sydney site).
std::unique_ptr<FakeRainbowAstroMount> make_mount() {
    auto mount = std::make_unique<FakeRainbowAstroMount>(FakeRainbowAstroMount::conformu_motion_config());
    REQUIRE(mount->ok());
    return mount;
}

std::unique_ptr<alpacacore::TelescopeDriver> make_driver(const FakeRainbowAstroMount& mount) {
    return ra::create_rainbowastro_telescope(0, mount.connection_info(kResponseTimeoutMs));
}

// An hour angle west of the meridian at Dec +30: above the fake's horizon limit at its southern site, so the GOTO is
// accepted and runs for seconds.
double ra_west_of_meridian(alpacacore::TelescopeDriver& scope, double hour_angle_hours) {
    return std::fmod(scope.get_sidereal_time() - hour_angle_hours + 24.0, 24.0);
}

void telescope_operate(alpacacore::test::StressCallGuard& guard, AlpacaDriver& d) {
    auto& scope = static_cast<alpacacore::TelescopeDriver&>(d);
    guard([&] { static_cast<void>(scope.get_right_ascension()); });
    guard([&] { static_cast<void>(scope.get_declination()); });
    guard([&] { static_cast<void>(scope.get_altitude()); });
    guard([&] { static_cast<void>(scope.get_azimuth()); });
    guard([&] { static_cast<void>(scope.get_slewing()); });
    guard([&] { static_cast<void>(scope.get_tracking()); });
    guard([&] { static_cast<void>(scope.get_at_park()); });
    guard([&] { static_cast<void>(scope.get_at_home()); });
    guard([&] { static_cast<void>(scope.get_side_of_pier()); });
    guard([&] { static_cast<void>(scope.get_sidereal_time()); });
    guard([&] { static_cast<void>(scope.get_destination_side_of_pier(ra_west_of_meridian(scope, 1.0), 30.0)); });
    guard([&] { static_cast<void>(scope.get_utc_date()); });
    guard([&] { static_cast<void>(scope.get_is_pulse_guiding()); });
    guard([&] { static_cast<void>(scope.get_guide_rate()); });
    guard([&] { static_cast<void>(scope.get_axis_rate_ranges(0)); });
    guard([&] { static_cast<void>(scope.get_device_state()); });
    guard([&] { scope.set_tracking(true); });
    guard([&] { scope.move_axis(0, 0.5); });  // not a preset: written into a slot and restored at the stop
    guard([&] { scope.move_axis(1, 0.5); });  // the same speed on the other axis shares the selected slot
    guard([&] { scope.move_axis(0, 0.0); });
    guard([&] { scope.move_axis(1, 0.0); });
    guard([&] { scope.pulse_guide(0, 50); });  // north (Dec)
    guard([&] { scope.pulse_guide(2, 50); });  // east (RA)
    guard([&] { scope.slew_to_coordinates_async(ra_west_of_meridian(scope, 1.0), 30.0); });
    guard([&] { scope.abort_slew(); });
    guard([&] { scope.park(); });
    guard([&] { scope.unpark(); });
    guard([&] { scope.set_tracking(false); });
}

}  // namespace

// Falsified by: rainbowastro_telescope_driver.cpp check_connected() throwing a code outside the guard's set
// (StressCallGuard reports it), or a getter waiting on the wire under mutex_ (the storm's settle-time reads go
// invalid).
TEST_CASE("Rainbow Astro Telescope - concurrency stress", "[rainbowastro][telescope][stress]") {
    auto mount = make_mount();
    auto driver = make_driver(*mount);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
    CHECK(alpacacore::test::concurrent_slew_settle_time_reads_are_valid(*driver));
    // The fake runs what the storm sends, so a GOTO and a MoveAxis really go out, not only their refusals.
    REQUIRE_NOTHROW(driver->set_tracking(true));
    const int gotos = mount->count(":MS#");
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(ra_west_of_meridian(*driver, 1.0), 30.0));
    CHECK(mount->wait_for_count(":MS#", gotos + 1, std::chrono::seconds(2)));
    REQUIRE_NOTHROW(driver->abort_slew());
    REQUIRE_NOTHROW(driver->move_axis(0, 0.5));
    REQUIRE_NOTHROW(driver->move_axis(0, 0.0));

    // The set REPLACES the default {NotConnected}: the storm runs CONNECTED over a mount that answers, so a live
    // driver's call also throws InvalidValue (a MoveAxis speed the selected slot cannot share), InvalidOperation (a
    // GOTO while a GOTO runs, a pulse during a slew, a call while a motion owns the axes), InvalidWhileParked (any
    // motion racing the storm's own Park), ValueNotSet and NotImplemented (the shared codes of unset and unsupported
    // members), and DriverException (a call that read a kept motion error: an AbortSlew from another thread cancels a
    // GOTO at the mount, which answers :MME#). A code outside this set is a driver defect, and guard.report() names it.
    alpacacore::test::StressCallGuard guard{
        alpacacore::AlpacaError::NotConnected,      alpacacore::AlpacaError::InvalidValue,
        alpacacore::AlpacaError::InvalidOperation,  alpacacore::AlpacaError::ValueNotSet,
        alpacacore::AlpacaError::NotImplemented,    alpacacore::AlpacaError::DriverException,
        alpacacore::AlpacaError::InvalidWhileParked};
    alpacacore::test::run_lifecycle_stress(*driver, [&guard](AlpacaDriver& d) { telescope_operate(guard, d); });

    // settle_connected() rather than a bare set_connected(): right after a storm the last async task may still be in
    // flight, so one sync disconnect can legitimately no-op against the pending-disconnect machinery.
    CHECK(alpacacore::test::settle_connected(*driver, false));

    INFO(guard.report());
    CHECK(guard.unexpected_count() == 0);
    CHECK(guard.total_calls() > 0);
}

// The issue-#100 destructor race over a fresh mount per iteration: the driver is destroyed while its connect (the
// identity read, the site, clock and preset reads, the first poll) may still be in flight, and on odd iterations
// with a disconnect racing it.
// Falsified by: rainbowastro_telescope_driver.cpp ~RainbowAstroTelescopeDriver() not calling shutdown_connection()
// first: the in-flight connect then runs on a destroyed driver (a sanitizer finding or a hang).
TEST_CASE("Rainbow Astro Telescope - destruction during connect", "[rainbowastro][telescope][stress]") {
    alpacacore::test::run_destruction_during_connect_stress_fresh_fake(
        [] { return make_mount(); },
        [](FakeRainbowAstroMount& mount) -> std::unique_ptr<AlpacaDriver> { return make_driver(mount); },
        // 25 iterations, not the default 100: each one starts a fake (a listener and a scheduler thread) and each
        // destruction joins the in-flight connect.
        25);
}

// What is live at destruction: the GOTO body watching a running GOTO, a pulse slot, the MoveAxis cap of a jog the
// GOTO replaced, and on half the passes a Park body (a host-side alt/az GOTO) and a disconnect in flight. Each
// destructor must join every slot and release the endpoint: the next driver on the same endpoint connects (a claim
// left held refuses it as "held by another entry").
// Falsified by: rainbowastro_telescope_driver.cpp ~RainbowAstroTelescopeDriver() skipping
// motion_slot_.cancel_all_and_join() or a pulse slot's join (a body outlives the driver), or
// rainbowastro_protocol_wrapper.cpp not resetting network_claim_ at the close (the last driver is refused).
TEST_CASE("Rainbow Astro Telescope - destruction mid-GOTO joins every body", "[rainbowastro][telescope][stress]") {
    // A body that deadlocks holding the state lock blocks the destructor: the case fails in 60 s instead of hanging.
    alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    auto mount = make_mount();
    for (int i = 0; i < 4; ++i) {
        INFO("pass " << i);
        auto driver = make_driver(*mount);
        REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
        REQUIRE_NOTHROW(driver->set_tracking(true));
        // The pulse first: a PulseGuide during a GOTO is refused.
        REQUIRE_NOTHROW(driver->pulse_guide(0, 300));
        const int gotos = mount->count(":MS#");
        REQUIRE_NOTHROW(driver->slew_to_coordinates_async(ra_west_of_meridian(*driver, 1.0), 30.0));
        CHECK(mount->wait_for_count(":MS#", gotos + 1, std::chrono::seconds(2)));
        CHECK(driver->get_slewing());
        if ((i / 2) % 2 != 0) {
            // Park during the GOTO: it stops the GOTO and starts the alt/az GOTO of the host-side park.
            REQUIRE_NOTHROW(driver->park());
            CHECK(driver->get_slewing());
        }
        if ((i % 2) != 0) {
            // Half the time a disconnect is also in flight at destruction.
            driver->disconnect();
        }
        driver.reset();
        // Every pass leaves the mount moving. Stopped from the test side (the :MME# goes to this call, not to a
        // driver), so the next pass's GOTO is not refused as a GOTO while one runs.
        static_cast<void>(mount->respond(":Q#"));
    }
    // The endpoint is free again: a last driver connects and disconnects cleanly.
    auto last = make_driver(*mount);
    CHECK(alpacacore::test::settle_connected(*last, true, std::chrono::seconds(5)));
    CHECK(alpacacore::test::settle_connected(*last, false));
}

// A disconnect racing a connect is never dropped, through either disconnect entry point.
// Falsified by: rainbowastro_telescope_driver.cpp set_connected() not consulting consume_pending_disconnect() on a
// connect, so a disconnect queued behind it is dropped and the driver settles connected.
TEST_CASE("Rainbow Astro Telescope - a racing disconnect is never dropped", "[rainbowastro][telescope][stress]") {
    auto mount = make_mount();
    auto driver = make_driver(*mount);
    CHECK_FALSE(alpacacore::test::connect_then_disconnect_settles_disconnected(*driver));
    CHECK_FALSE(alpacacore::test::connected_then_connect_disconnect_settles_disconnected(*driver, false));
    CHECK_FALSE(alpacacore::test::connected_then_connect_disconnect_settles_disconnected(*driver, true));
}
