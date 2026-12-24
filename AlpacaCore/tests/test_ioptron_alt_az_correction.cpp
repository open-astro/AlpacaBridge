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

// Issue #4016: an Alt/Az slew aims at the RA/Dec its Alt/Az had when it started, so it lands off by the sky's motion
// during the slew. One correcting GOTO after the landing brings the mount to the request. The travel time comes from
// FakeMountMotionModel on the task clock; the cases that script a status use the fake's scripted mode.

#include <alpacacore/telescope_driver.h>
#include <alpacacore/util/pointing.h>
#include <alpacacore/vendor/ioptron/ioptron_protocol_wrapper.h>
#include <alpacacore/vendor/ioptron/ioptron_telescope_driver.h>

#include <cerrno>
#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <numbers>
#include <string>
#include <utility>

#include "catch2_compat.h"
#include "driver_rig.h"
#include "fake_ioptron_mount.h"
#include "mount_sequence.h"
#include "send_fault_guard.h"

namespace {

using namespace std::chrono_literals;
using alpacacore::AlpacaException;
using alpacacore::TelescopeDriver;
using alpacacore::test::advance_polling;
using alpacacore::test::FakeIoptronMount;
using alpacacore::test::FakeMountMotionModel;
using alpacacore::test::FakeTaskClock;
using alpacacore::test::run_stepping_clock;
using alpacacore::test::step_until;
using alpacacore::test::wait_until;
namespace io = alpacacore::vendor::ioptron;

constexpr double kAltitude = 50.0;
constexpr double kAzimuth = 150.0;
constexpr double kOnTargetArcsec = 90.0;  // the 60 arcsec skip limit plus the last polls of an untracked mount

std::unique_ptr<TelescopeDriver> connected(io::ConnectionInfo info, FakeTaskClock& clock) {
    auto driver = io::create_ioptron_telescope_with_site(0, info, std::nullopt, std::nullopt, std::nullopt,
                                                         /*sync_time_on_connect=*/false, clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    wait_for_ioptron_connect_parked(clock);
    return driver;
}

io::ConnectionInfo tcp(int port) {
    io::ConnectionInfo info;
    info.type = io::ConnectionType::Network;
    info.host = "127.0.0.1";
    info.tcp_port = port;
    return info;
}

FakeMountMotionModel::Config motion(FakeTaskClock& clock) {
    auto config = FakeIoptronMount::conformu_motion_config();
    config.slew_deg_per_s = 1.5;  // about 30 s from the pole to the request
    return alpacacore::test::sequence_motion(std::move(config), clock);
}

std::string slewing_error(TelescopeDriver& driver) {
    try {
        (void)driver.get_slewing();
        return {};
    } catch (const AlpacaException& e) {
        return e.what();
    }
}

std::string message_of(const std::exception_ptr& error) {
    if (!error) return {};
    try {
        std::rethrow_exception(error);
    } catch (const std::exception& e) {
        return e.what();
    }
}

bool contains(const std::string& text, const std::string& part) { return text.find(part) != std::string::npos; }

// A mount that moves over time, at the pole with Tracking off. Its :GUT# is the model's time, so the driver and the
// model share one sidereal time.
struct MovingRig {
    explicit MovingRig(const std::string& model = "0025") : mount(model, motion(clock)) {
        REQUIRE(mount.ok());
        driver = connected(tcp(mount.port()), clock);
    }
    ~MovingRig() { driver->set_connected(false); }

    // The Alt/Az of what the client reads as RightAscension and Declination: the mount's position plus the Sync offset.
    std::pair<double, double> reported_alt_az() {
        FakeMountMotionModel sky(motion(clock));
        sky.set_position(driver->get_right_ascension(), driver->get_declination());
        return {sky.altitude_degrees(), sky.azimuth_degrees()};
    }

    void check_on_request() {
        const auto [altitude, azimuth] = reported_alt_az();
        CAPTURE(altitude, azimuth);
        CHECK(std::abs(altitude - kAltitude) * 3600.0 < kOnTargetArcsec);
        CHECK(std::abs(azimuth - kAzimuth) * 3600.0 * std::cos(kAltitude * std::numbers::pi / 180.0) < kOnTargetArcsec);
    }

    // A Sync that leaves an offset of 0.1 h and 2 degrees.
    void sync_with_offset() {
        driver->set_tracking(true);
        driver->sync_to_coordinates(alpacacore::util::wrap_hours(mount.motion()->ra_hours() + 0.1),
                                    mount.motion()->dec_degrees() + 2.0);
        driver->set_tracking(false);
        advance_polling(clock, 3s);  // past the read-back window of the write
    }

    // One Alt/Az slew to its end; returns what it failed with.
    std::string slew(bool synchronous, double altitude = kAltitude, double azimuth = kAzimuth) {
        if (synchronous) {
            return message_of(run_stepping_clock(clock, [&] { driver->slew_to_alt_az(altitude, azimuth); }));
        }
        const int gotos = mount.count(":MS1#");
        driver->slew_to_alt_az_async(altitude, azimuth);
        REQUIRE(wait_until([&] { return mount.count(":MS1#") > gotos; }));
        return ends();
    }

    std::string ends() {
        REQUIRE(step_until(clock, [&] { return !slewing_error(*driver).empty() || !driver->get_slewing(); },
                           {.limit = 120s}));
        return slewing_error(*driver);
    }

    // Steps until the correcting GOTO is out.
    void wait_for_correction() {
        REQUIRE(step_until(clock, [&] { return mount.count(":MS1#") == 2; }, {.limit = 120s}));
    }

    FakeTaskClock clock;
    FakeIoptronMount mount;
    std::unique_ptr<TelescopeDriver> driver;
};

// A scripted GOTO (0025: no settle gate): :MS1# puts the mount on its target with status 2, land() ends it.
struct ScriptedRig {
    explicit ScriptedRig(const std::string& model = "0025") : mount(model, /*landing_ra_error_arcsec=*/0.0) {
        REQUIRE(mount.ok());
        mount.set_gps(0, -33.856784, 151.215297);  // made-up site (Sydney Opera House)
        mount.set_system_status(0);
        mount.set_status_on_command(":MS1#", 2);
        mount.set_status_on_command(":ST0#", 0);
        mount.set_position(0.0, -60.0);
        driver = connected(tcp(mount.port()), clock);
    }
    ~ScriptedRig() { driver->set_connected(false); }

    // An async slew that ran for `travel`; the mount stands on the GOTO's target.
    void run(std::chrono::seconds travel, double azimuth = kAzimuth) {
        driver->slew_to_alt_az_async(kAltitude, azimuth);
        REQUIRE(wait_until([&] { return mount.count(":MS1#") == 1; }));
        advance_polling(clock, travel);
        REQUIRE(driver->get_slewing());
    }
    void ticks(int n) {
        for (int i = 0; i < n; ++i) advance_polling(clock, 250ms);
    }

    FakeTaskClock clock;
    FakeIoptronMount mount;
    std::unique_ptr<TelescopeDriver> driver;
};

}  // namespace

TEST_CASE("iOptron Alt/Az correction - a slew of 30 s ends on the requested Alt/Az",
          "[ioptron][telescope][unit][fake][altaz-correction]") {
    const std::string model = GENERATE("0025", "0036");  // without and with the settle gate
    const bool synchronous = GENERATE(false, true);
    const bool synced = GENERATE(false, true);
    CAPTURE(model, synchronous, synced);
    MovingRig rig(model);
    if (synced) rig.sync_with_offset();
    CHECK(rig.slew(synchronous) == "");
    rig.check_on_request();
    CHECK(rig.mount.count(":MS1#") == 2);
    CHECK(rig.mount.count(":Q#") == 0);
    CHECK_FALSE(rig.driver->get_tracking());
    advance_polling(rig.clock, 5s);
    CHECK_FALSE(rig.driver->get_slewing());
    CHECK_FALSE(rig.driver->get_tracking());
    CHECK(rig.mount.count(":MS1#") == 2);
}

TEST_CASE("iOptron Alt/Az correction - a landing within 60 arcsec is not corrected, also after a Sync",
          "[ioptron][telescope][unit][fake][altaz-correction]") {
    const bool synchronous = GENERATE(false, true);
    const bool synced = GENERATE(false, true);
    CAPTURE(synchronous, synced);
    MovingRig rig;
    rig.mount.motion()->set_position(alpacacore::util::wrap_hours(rig.mount.motion()->lst_hours() + 1.0), -60.0);
    advance_polling(rig.clock, 1s);
    if (synced) rig.sync_with_offset();
    const auto [altitude, azimuth] = rig.reported_alt_az();
    CHECK(rig.slew(synchronous, altitude + 0.5, azimuth) == "");  // well under 1 s of travel
    CHECK(rig.mount.count(":MS1#") == 1);
    CHECK_FALSE(rig.driver->get_tracking());
}

TEST_CASE("iOptron Alt/Az correction - a correction that also misses is not corrected again",
          "[ioptron][telescope][unit][fake][altaz-correction]") {
    MovingRig rig;
    rig.driver->slew_to_alt_az_async(kAltitude, kAzimuth);
    rig.wait_for_correction();
    auto& model = *rig.mount.motion();
    model.stop();
    model.set_position(alpacacore::util::wrap_hours(model.ra_hours() + 0.02), model.dec_degrees());  // 1080 arcsec
    CHECK(rig.ends() == "");
    advance_polling(rig.clock, 5s);
    CHECK(rig.mount.count(":MS1#") == 2);
    CHECK_FALSE(rig.driver->get_tracking());
}

TEST_CASE("iOptron Alt/Az correction - AbortSlew ends the slew and its correction",
          "[ioptron][telescope][unit][fake][altaz-correction]") {
    const bool in_correction = GENERATE(false, true);
    CAPTURE(in_correction);
    MovingRig rig;
    rig.driver->slew_to_alt_az_async(kAltitude, kAzimuth);
    REQUIRE(wait_until([&] { return rig.mount.count(":MS1#") == 1; }));
    if (in_correction) {
        rig.wait_for_correction();
    } else {
        advance_polling(rig.clock, 10s);
    }
    REQUIRE(rig.mount.motion()->slewing());
    const int gotos = rig.mount.count(":MS1#");
    rig.driver->abort_slew();
    CHECK_FALSE(rig.mount.motion()->slewing());
    CHECK(alpacacore::test::slewing_ends_verified(*rig.driver, rig.clock));
    advance_polling(rig.clock, 40s);
    CHECK(rig.mount.count(":MS1#") == gotos);
    CHECK_FALSE(rig.driver->get_slewing());
    CHECK_FALSE(rig.driver->get_tracking());
}

TEST_CASE("iOptron Alt/Az correction - another motion command ends the request",
          "[ioptron][telescope][unit][fake][altaz-correction]") {
    MovingRig rig;
    rig.driver->slew_to_alt_az_async(kAltitude, kAzimuth);
    REQUIRE(wait_until([&] { return rig.mount.count(":MS1#") == 1; }));
    advance_polling(rig.clock, 10s);
    const auto now = rig.mount.motion()->state();
    rig.driver->slew_to_coordinates_async(alpacacore::util::wrap_hours(now.ra_hours + 1.0), now.dec_degrees);
    CHECK(rig.ends() == "");
    advance_polling(rig.clock, 5s);
    CHECK(rig.mount.count(":MS1#") == 2);  // the client's two, no correction
    CHECK(rig.driver->get_tracking());
}

TEST_CASE("iOptron Alt/Az correction - a correction the mount refuses is the slew's error",
          "[ioptron][telescope][unit][fake][altaz-correction][goto-safety]") {
    const bool synchronous = GENERATE(false, true);
    CAPTURE(synchronous);
    MovingRig rig;
    rig.mount.set_on_command([&](const std::string& command) {
        if (command == ":ST0#") rig.mount.set_reject_goto(true);  // the landing's, before the correction
    });
    const std::string error = rig.slew(synchronous);
    CAPTURE(error);
    CHECK(
        contains(error, synchronous ? "SlewToAltAz failed: the mount landed " : "SlewToAltAzAsync failed: the mount"));
    CHECK(contains(error, "the correcting GOTO failed: Slew rejected by mount"));
    CHECK(contains(slewing_error(*rig.driver), "the correcting GOTO failed"));
    advance_polling(rig.clock, 5s);
    CHECK(rig.mount.count(":MS1#") == 2);
    CHECK_FALSE(rig.driver->get_tracking());
    rig.driver->abort_slew();
    CHECK(slewing_error(*rig.driver) == "");
}

TEST_CASE("iOptron Alt/Az correction - the client's Tracking write during the slew stays after the correction",
          "[ioptron][telescope][unit][fake][altaz-correction]") {
    const bool tracking = GENERATE(true, false);
    const bool in_correction = GENERATE(false, true);
    CAPTURE(tracking, in_correction);
    MovingRig rig;
    rig.driver->slew_to_alt_az_async(kAltitude, kAzimuth);
    if (in_correction) {
        rig.wait_for_correction();
    } else {
        REQUIRE(wait_until([&] { return rig.mount.count(":MS1#") == 1; }));
        advance_polling(rig.clock, 10s);
    }
    rig.driver->set_tracking(!tracking);
    rig.driver->set_tracking(tracking);
    CHECK(rig.ends() == "");
    CHECK(rig.mount.count(":MS1#") == 2);
    rig.check_on_request();
    advance_polling(rig.clock, 5s);
    CHECK(rig.driver->get_tracking() == tracking);
    CHECK(rig.mount.motion()->tracking() == tracking);
}

// A stop on the hand controller or at a limit: the driver must not start the mount again.
TEST_CASE("iOptron Alt/Az correction - a mount stopped far from the GOTO's own target is not sent on",
          "[ioptron][telescope][unit][fake][altaz-correction][goto-safety]") {
    MovingRig rig;
    rig.driver->slew_to_alt_az_async(kAltitude, kAzimuth);
    REQUIRE(wait_until([&] { return rig.mount.count(":MS1#") == 1; }));
    advance_polling(rig.clock, 10s);
    rig.mount.motion()->stop();
    CHECK(rig.ends() == "");
    advance_polling(rig.clock, 5s);
    CHECK(rig.mount.count(":MS1#") == 1);
    CHECK_FALSE(rig.mount.motion()->slewing());
}

// The status can read stopped while the GOTO still moves (the HAE29C over Wi-Fi). The one correction waits for rest.
TEST_CASE("iOptron Alt/Az correction - a status that reads stopped too early sends no correction yet",
          "[ioptron][telescope][unit][fake][altaz-correction]") {
    ScriptedRig rig;
    rig.run(20s);
    const double ra = rig.mount.ra_hours();
    const double dec = rig.mount.dec_degrees();
    rig.mount.set_system_status(1);
    for (int i = 0; i < 8; ++i) {
        rig.mount.set_position(ra, dec + 0.02 * (8 - i));  // 72 arcsec per tick, 576 to 72 arcsec short
        rig.ticks(1);
        CHECK(rig.driver->get_slewing());
    }
    CHECK(rig.mount.count(":MS1#") == 1);
    rig.mount.set_position(ra, dec);
    rig.ticks(4);
    CHECK(rig.mount.count(":MS1#") == 2);
}

// A link with slow polls: an untracked mount at rest gains 45 arcsec in RA between two reads 3 s apart.
TEST_CASE("iOptron Alt/Az correction - an untracked mount at rest is corrected when the polls are far apart",
          "[ioptron][telescope][unit][fake][altaz-correction]") {
    ScriptedRig rig;
    rig.run(20s, /*azimuth=*/0.0);  // near Dec 0, where RA counts in full
    const double ra = rig.mount.ra_hours();
    const double dec = rig.mount.dec_degrees();
    rig.mount.set_system_status(0);  // landed; this firmware does not track after it
    for (int i = 1; i <= 4 && rig.mount.count(":MS1#") == 1; ++i) {
        rig.mount.set_position(ra + i * 45.12 / 3600.0 / 15.0, dec);
        advance_polling(rig.clock, 3s);  // one poll
    }
    CHECK(rig.mount.count(":MS1#") == 2);
    CHECK(slewing_error(*rig.driver) == "");
}

TEST_CASE("iOptron Alt/Az correction - a mount that never rests is stopped at the slew's deadline",
          "[ioptron][telescope][unit][fake][altaz-correction][goto-safety]") {
    const bool synchronous = GENERATE(false, true);
    CAPTURE(synchronous);
    ScriptedRig rig;
    rig.mount.set_status_on_command(":MS1#", 1);
    rig.mount.set_position_drift_per_read(400.0);
    const auto began = rig.clock.now();
    std::string error;
    if (synchronous) {
        error = message_of(run_stepping_clock(rig.clock, [&] { rig.driver->slew_to_alt_az(kAltitude, kAzimuth); }));
        CHECK(contains(error, "SlewToAltAz timed out"));
    } else {
        rig.driver->slew_to_alt_az_async(kAltitude, kAzimuth);
        REQUIRE(wait_until([&] { return rig.mount.count(":MS1#") == 1; }));
        REQUIRE(step_until(rig.clock, [&] { return !slewing_error(*rig.driver).empty(); }, {.limit = 310s}));
        CHECK(contains(slewing_error(*rig.driver), "did not settle within"));
    }
    CHECK(rig.clock.now() - began < 75s);
    CHECK(rig.mount.count(":Q#") >= 1);
    CHECK(rig.mount.count(":MS1#") == 1);
}

// The mount tracks on, so a second GOTO would hide that the slew left it in the wrong state.
TEST_CASE("iOptron Alt/Az correction - a :ST0# that cannot be sent leaves no correction",
          "[ioptron][telescope][unit][fake][altaz-correction][goto-safety]") {
    ScriptedRig rig;
    rig.run(20s);
    alpacacore::test::SendFaultGuard<io::iOptronProtocolWrapper> fault(
        EHOSTUNREACH, [](const std::string& command) { return command == ":ST0#"; });
    fault.arm();
    rig.mount.set_system_status(1);
    rig.ticks(6);
    CHECK(fault.failed() == 1);
    CHECK(contains(slewing_error(*rig.driver), "The slew landed, but Tracking could not be turned off"));
    CHECK(rig.mount.count(":MS1#") == 1);
}

// The settle trim (#3449) drives to the RA of the GOTO, which is old by the time the trim has run.
TEST_CASE("iOptron Alt/Az correction - a HAE29C gets no trim pulse after an Alt/Az slew",
          "[ioptron][telescope][unit][fake][altaz-correction]") {
    ScriptedRig rig("0036");
    rig.mount.set_landing_ra_error(12.0);
    rig.run(20s);
    rig.mount.set_system_status(1);
    REQUIRE(step_until(rig.clock, [&] { return rig.mount.count(":MS1#") == 2; }, {.limit = 5s}));
    rig.ticks(9);
    rig.mount.set_system_status(1);
    REQUIRE(step_until(rig.clock, [&] { return !rig.driver->get_slewing(); }, {.limit = 10s}));
    CHECK(rig.mount.count(":ZQ") == 0);
    CHECK(rig.mount.count(":ZS") == 0);
    CHECK(rig.mount.count(":MS1#") == 2);
}

TEST_CASE("iOptron Alt/Az correction - a link lost at the correction reads NotConnected",
          "[ioptron][telescope][unit][fake][altaz-correction][goto-safety]") {
    FakeTaskClock clock;
    alpacacore::test::PtyIoptronMount mount("0025");
    mount.model().set_gps(0, -33.856784, 151.215297);
    mount.model().set_system_status(0);
    mount.model().set_status_on_command(":MS1#", 2);
    mount.model().set_status_on_command(":ST0#", 0);
    mount.model().set_position(0.0, -60.0);
    io::ConnectionInfo info;
    info.type = io::ConnectionType::Serial;
    info.port_path = mount.slave_path();
    auto driver = connected(info, clock);
    driver->slew_to_alt_az_async(kAltitude, kAzimuth);
    REQUIRE(wait_until([&] { return mount.model().count(":MS1#") == 1; }));
    advance_polling(clock, 20s);
    mount.unplug_on([](const std::string& command) { return command == ":MS1#"; });
    mount.model().set_system_status(1);
    REQUIRE(step_until(clock, [&] { return mount.unplugged(); }, {.limit = 5s}));
    CHECK(wait_until([&] { return !driver->get_connected(); }));
    CHECK(alpacacore::test::error_code_of([&] { (void)driver->get_slewing(); }) ==
          alpacacore::AlpacaError::NotConnected);
    driver->set_connected(false);
}
