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

// Issue #3149: cases for the Mull survivors of ioptron_telescope_driver.cpp lines 387-2181 (group T1). Each case names
// the mutation it falsifies; the triage of the rest is in the issue's verdict file.

#include <alpacacore/telescope_driver.h>
#include <alpacacore/util/host_clock_trust.h>
#include <alpacacore/util/link_health.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/util/pointing.h>
#include <alpacacore/vendor/ioptron/ioptron_protocol_wrapper.h>
#include <alpacacore/vendor/ioptron/ioptron_telescope_driver.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <system_error>
#include <thread>
#include <vector>

#include "catch2_compat.h"
#include "driver_rig.h"
#include "fake_ioptron_mount.h"
#include "fake_task_clock.h"
#include "send_fault_guard.h"

namespace {

namespace io = alpacacore::vendor::ioptron;
namespace AlpacaError = alpacacore::AlpacaError;
using alpacacore::TelescopeDriver;
using alpacacore::test::advance_polling;
using alpacacore::test::age_past_connect_grace;
using alpacacore::test::error_code_of;
using alpacacore::test::FakeIoptronMount;
using alpacacore::test::FakeTaskClock;
using alpacacore::test::PtyIoptronMount;
using alpacacore::test::require_alpaca_error;
using alpacacore::test::wait_for_ioptron_connect_parked;
using alpacacore::test::wait_until;
using std::chrono::milliseconds;
using std::chrono::seconds;

constexpr double kSidereal = 360.0 / 86164.0905;    // the driver's kSiderealRateDegPerSec
constexpr double kHalfGuideRate = 0.5 * kSidereal;  // the fake's default :AG# reply, "5050#"

io::ConnectionInfo tcp_endpoint(int port) {
    io::ConnectionInfo info;
    info.type = io::ConnectionType::Network;
    info.host = "127.0.0.1";
    info.tcp_port = port;
    return info;
}

io::ConnectionInfo serial_endpoint(const std::string& path) {
    io::ConnectionInfo info;
    info.type = io::ConnectionType::Serial;
    info.port_path = path;
    return info;
}

// No site or time sync on connect: the clock-sync body sends nothing.
std::unique_ptr<TelescopeDriver> make_driver(const io::ConnectionInfo& info, FakeTaskClock& clock) {
    return io::create_ioptron_telescope_with_site(0, info, std::nullopt, std::nullopt, std::nullopt,
                                                  /*sync_time_on_connect=*/false, clock);
}

std::unique_ptr<TelescopeDriver> connected_driver(FakeIoptronMount& mount, FakeTaskClock& clock) {
    REQUIRE(mount.ok());
    auto driver = make_driver(tcp_endpoint(mount.port()), clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    wait_for_ioptron_connect_parked(clock);
    return driver;
}

// `n` poll periods on the task clock, one poll cycle each.
void poll_ticks(FakeTaskClock& clock, int n) {
    for (int i = 0; i < n; ++i) advance_polling(clock, milliseconds(250));
}

// One poll period, repeated until the poll's :GLS# read reaches the fake.
void poll_tick_until_read(FakeTaskClock& clock, FakeIoptronMount& mount) {
    const int before = mount.count(":GLS#");
    for (int attempt = 0; attempt < 100; ++attempt) {
        poll_ticks(clock, 1);
        if (mount.count(":GLS#") > before) return;
        std::this_thread::sleep_for(milliseconds(10));  // real time: the poll thread has yet to park
    }
    FAIL("no poll cycle read :GLS# in 100 poll periods");
}

// Three failed polls latch the fault (#728), and a fault standing past the staleness bound loses the link.
void lose_link_by_stale_fault(TelescopeDriver& driver, FakeTaskClock& clock, FakeIoptronMount& mount) {
    wait_for_ioptron_connect_parked(clock);
    mount.set_fail_reads(true);
    for (int i = 0; i < 3; ++i) poll_tick_until_read(clock, mount);
    REQUIRE_FALSE(driver.get_link_fault().empty());
    advance_polling(clock, alpacacore::util::kLinkStalenessBound);
    require_alpaca_error([&] { (void)driver.get_tracking(); }, AlpacaError::NotConnected);
    REQUIRE_FALSE(driver.get_connected());
    mount.set_fail_reads(false);
}

bool wait_for_command(const FakeIoptronMount& mount, const std::string& prefix, int n) {
    return wait_until([&] { return mount.count(prefix) >= n; }, seconds(5));
}

std::string slewing_failure(TelescopeDriver& driver) {
    try {
        (void)driver.get_slewing();
        return "";
    } catch (const alpacacore::AlpacaException& e) {
        return e.what();
    }
}

bool contains(const std::string& text, const std::string& part) { return text.find(part) != std::string::npos; }

// iOptron wire units: 0.01 arcsec. RA hours and Dec degrees of a whole number of units, as the fake reports them.
double ra_of_units(long long units) { return static_cast<double>(units) / 5400000.0; }
double dec_of_units(long long units) { return static_cast<double>(units) / 360000.0; }

// An async GOTO to (ra, dec), and the fake has handled its :MS1#: it stands at the target plus its landing error.
void goto_and_wait_landed(TelescopeDriver& driver, FakeIoptronMount& mount, double ra, double dec,
                          double landing_ra_error_arcsec) {
    driver.slew_to_coordinates_async(ra, dec);
    REQUIRE(wait_for_command(mount, ":MS1#", 1));
    const long long ra_units = std::llround(ra * 5400000.0) + std::llround(landing_ra_error_arcsec * 100.0);
    const long long dec_units = std::llround(dec * 360000.0);
    REQUIRE(wait_until([&] {
        return std::llround(mount.ra_hours() * 5400000.0) == ra_units &&
               std::llround(mount.dec_degrees() * 360000.0) == dec_units;
    }));
}

// A thread for each MoveAxis cap slot that never runs the cap body, so a case may hold a jog on the task clock.
void idle_move_axis_caps(TelescopeDriver& driver, FakeTaskClock& clock) {
    io::seams_for_testing(driver).move_axis_cap_spawn.set(
        [&clock](std::function<void()>) { return clock.spawn_without_body(); });
}

// The state poll thread of the latest Connect, from the poll's spawn seam: wait_for_waiters() counts every task parked
// on the clock, so a case where more than the poll and the clock-sync body park names the poll by its thread.
std::shared_ptr<std::atomic<std::thread::id>> record_poll_thread(TelescopeDriver& driver) {
    auto id = std::make_shared<std::atomic<std::thread::id>>();
    io::seams_for_testing(driver).state_poll_spawn.set([id](std::function<void()> body) {
        std::thread thread(std::move(body));
        id->store(thread.get_id());
        return thread;
    });
    return id;
}

// A by-id style path whose target a case can move (the serial relink cases).
class RelinkPort {
public:
    RelinkPort() {
        static std::atomic<int> serial{0};
        path_ = std::filesystem::temp_directory_path() /
                ("ioptron-t1-" + std::to_string(::getpid()) + "-" + std::to_string(serial.fetch_add(1)));
        std::filesystem::remove(path_);
    }
    ~RelinkPort() {
        std::error_code ec;
        std::filesystem::remove(path_, ec);
    }
    RelinkPort(const RelinkPort&) = delete;
    RelinkPort& operator=(const RelinkPort&) = delete;
    void point_at(const std::string& target) {
        std::filesystem::remove(path_);
        std::filesystem::create_symlink(target, path_);
    }
    void point_nowhere() {
        std::filesystem::remove(path_);
        std::filesystem::create_symlink(path_.string() + "-gone", path_);
    }
    std::string path() const { return path_.string(); }

private:
    std::filesystem::path path_;
};

}  // namespace

// ── Raw commands ─────────────────────────────────────────────────────────────────────────────────────────────────

TEST_CASE("iOptron telescope - CommandBool and CommandString send a motion command once the device allows it",
          "[ioptron][telescope][unit][fake][goto-safety]") {
    FakeIoptronMount mount("0025", /*landing_ra_error_arcsec=*/0.0);
    FakeTaskClock clock;
    auto driver = connected_driver(mount, clock);
    driver->set_allow_raw_motion_commands(true);
    // :CM# (Sync) is not on the read list. The fake answers it "0#", so the exchange completes.
    CHECK_FALSE(driver->command_bool(":CM#", true));
    CHECK(mount.count(":CM#") == 1);
    CHECK(driver->command_string(":CM#", true) == "0");
    CHECK(mount.count(":CM#") == 2);
    driver->set_connected(false);
}

// ── Range checks ─────────────────────────────────────────────────────────────────────────────────────────────────

TEST_CASE("iOptron telescope - SiteElevation accepts both ends of its range", "[ioptron][telescope][unit]") {
    FakeIoptronMount mount("0025", /*landing_ra_error_arcsec=*/0.0);
    FakeTaskClock clock;
    auto driver = connected_driver(mount, clock);  // the read needs a connection (#3921)
    REQUIRE_NOTHROW(driver->set_site_elevation(-300.0));
    CHECK(driver->get_site_elevation() == -300.0);
    REQUIRE_NOTHROW(driver->set_site_elevation(10000.0));
    CHECK(driver->get_site_elevation() == 10000.0);
    require_alpaca_error([&] { driver->set_site_elevation(-300.5); }, AlpacaError::InvalidValue);
    require_alpaca_error([&] { driver->set_site_elevation(10000.5); }, AlpacaError::InvalidValue);
}

// The range check runs before the connection check, so a rate at the bottom of the range passes it and meets
// NotConnected; one below it is InvalidValue.
TEST_CASE("iOptron telescope - a guide rate at the bottom of either axis range passes the range check",
          "[ioptron][telescope][unit][guide-rate]") {
    auto driver = io::create_ioptron_telescope(0, serial_endpoint("/dev/null"));
    CHECK(error_code_of([&] { driver->set_guide_rate_right_ascension(0.01 * kSidereal); }) ==
          AlpacaError::NotConnected);
    CHECK(error_code_of([&] { driver->set_guide_rate_declination(0.10 * kSidereal); }) == AlpacaError::NotConnected);
    CHECK(error_code_of([&] { driver->set_guide_rate_right_ascension(0.009 * kSidereal); }) ==
          AlpacaError::InvalidValue);
    CHECK(error_code_of([&] { driver->set_guide_rate_declination(0.09 * kSidereal); }) == AlpacaError::InvalidValue);
}

// The range is widened by 1e-9 for rounding: a fraction exactly that far outside a range end still passes. The two
// rates below divide by the sidereal rate to exactly 0.01 - 1e-9 and 0.90 + 1e-9 (as doubles).
TEST_CASE("iOptron telescope - a guide rate exactly 1e-9 outside the RA range passes the range check",
          "[ioptron][telescope][unit][guide-rate]") {
    auto driver = io::create_ioptron_telescope(0, serial_endpoint("/dev/null"));
    constexpr double kLowestRa = 0x1.5e7b75db1f28ep-15;  // 0.009999999 x sidereal
    constexpr double kHighestRa = 0x1.ecdda10038166p-9;  // 0.900000001 x sidereal
    REQUIRE(kLowestRa / kSidereal == 0.01 - 1e-9);
    REQUIRE(kHighestRa / kSidereal == 0.90 + 1e-9);
    CHECK(error_code_of([&] { driver->set_guide_rate_right_ascension(kLowestRa); }) == AlpacaError::NotConnected);
    CHECK(error_code_of([&] { driver->set_guide_rate_right_ascension(kHighestRa); }) == AlpacaError::NotConnected);
}

// ── Pier side and site ───────────────────────────────────────────────────────────────────────────────────────────

// The hour angle is the sidereal time less the RA: positive (pier side 0) west of the meridian, negative (1) east.
// Two longitudes 180 degrees apart put the sidereal time 12 h apart, so no fixed sidereal time fits both.
TEST_CASE("iOptron telescope - DestinationSideOfPier follows the hour angle on both sides of the meridian",
          "[ioptron][telescope][unit][fake][pier-side]") {
    FakeIoptronMount mount("0025", /*landing_ra_error_arcsec=*/0.0);
    FakeTaskClock clock;
    auto driver = connected_driver(mount, clock);
    for (const double longitude : {90.0, -90.0}) {
        driver->set_site_longitude(longitude);
        const double lst = driver->get_sidereal_time();
        for (const double offset : {-9.0, -3.0, 3.0, 9.0}) {
            CAPTURE(longitude, lst, offset);
            const double ra = alpacacore::util::wrap_hours(lst + offset);
            CHECK(driver->get_destination_side_of_pier(ra, 0.0) == alpacacore::util::pier_side_for_hour_angle(-offset));
        }
    }
    driver->set_connected(false);
}

// A latitude of exactly 0 is in the northern hemisphere, both as the stored latitude and as a new one, and :SHE1# says
// so to the mount.
TEST_CASE("iOptron telescope - a SiteLatitude of exactly zero is the northern hemisphere",
          "[ioptron][telescope][unit][fake][site]") {
    FakeIoptronMount mount("0025", /*landing_ra_error_arcsec=*/0.0);
    mount.set_gps(0, 0.0, 0.0);  // the mount's stored site: latitude 0, longitude 0
    FakeTaskClock clock;
    auto driver = connected_driver(mount, clock);
    REQUIRE(driver->get_site_latitude() == 0.0);
    REQUIRE_NOTHROW(driver->set_site_latitude(10.0));  // from 0: no hemisphere change on a tracking mount
    CHECK(mount.count(":SHE1#") == 1);
    CHECK(mount.count(":SHE0#") == 0);
    REQUIRE_NOTHROW(driver->set_site_latitude(0.0));  // to 0: no hemisphere change either
    CHECK(mount.count(":SHE1#") == 2);
    CHECK(mount.count(":SHE0#") == 0);
    driver->set_connected(false);
}

// ── MoveAxis ─────────────────────────────────────────────────────────────────────────────────────────────────────

TEST_CASE("iOptron telescope - MoveAxis sends the arrow speed of the jog rate and none for a stop",
          "[ioptron][telescope][unit][fake][moveaxis]") {
    FakeIoptronMount mount("0025", /*landing_ra_error_arcsec=*/0.0);
    FakeTaskClock clock;
    auto driver = connected_driver(mount, clock);
    idle_move_axis_caps(*driver, clock);
    const auto rates = driver->get_axis_rate_ranges(0);
    REQUIRE(rates.size() >= 2);
    driver->move_axis(0, rates[1].first);
    CHECK(mount.count(":SR2#") == 1);
    CHECK(mount.count(":SR") == 1);
    driver->move_axis(0, 0.0);
    CHECK(mount.count(":SR") == 1);  // a stop sends no speed
    driver->set_connected(false);
}

TEST_CASE("iOptron telescope - stopping a Dec MoveAxis sends :qD# and ends Slewing",
          "[ioptron][telescope][unit][fake][moveaxis]") {
    FakeIoptronMount mount("0025", /*landing_ra_error_arcsec=*/0.0);
    FakeTaskClock clock;
    auto driver = connected_driver(mount, clock);
    idle_move_axis_caps(*driver, clock);
    driver->move_axis(1, driver->get_axis_rate_range(1).first);
    REQUIRE(driver->get_slewing());
    REQUIRE(mount.count(":qD#") == 0);
    driver->move_axis(1, 0.0);
    CHECK(mount.count(":qD#") == 1);
    CHECK_FALSE(driver->get_slewing());
    driver->set_connected(false);
}

// #3904: the Disconnect sends the stop of the jogging axis alone, which leaves a GOTO of the other running. ":Q#" would
// end both.
TEST_CASE("iOptron telescope - a Disconnect during a MoveAxis sends that axis's stop and no :Q#",
          "[ioptron][telescope][unit][fake][moveaxis]") {
    FakeIoptronMount mount("0025", /*landing_ra_error_arcsec=*/0.0);
    FakeTaskClock clock;
    auto driver = connected_driver(mount, clock);
    idle_move_axis_caps(*driver, clock);
    int axis = 0;
    SECTION("RA") { axis = 0; }
    SECTION("Dec") { axis = 1; }
    driver->move_axis(axis, driver->get_axis_rate_range(axis).first);
    driver->set_connected(false);
    REQUIRE(wait_until([&] { return mount.count(axis == 0 ? ":qR#" : ":qD#") == 1; }));
    CHECK(mount.count(axis == 0 ? ":qD#" : ":qR#") == 0);
    CHECK(mount.count(":Q#") == 0);
}

// The mount parked under the jog, by its hand controller. The stop goes out before the parked check, and the Tracking
// from before the jog does not come back on a parked mount.
TEST_CASE("iOptron telescope - MoveAxis at rate 0 on a mount that parked stops the axis and starts no tracking (#3905)",
          "[ioptron][telescope][unit][fake][moveaxis]") {
    FakeIoptronMount mount("0025", /*landing_ra_error_arcsec=*/0.0);
    FakeTaskClock clock;
    auto driver = connected_driver(mount, clock);
    idle_move_axis_caps(*driver, clock);
    age_past_connect_grace(clock);
    driver->set_tracking(true);
    int axis = 0;
    SECTION("RA") { axis = 0; }
    SECTION("Dec") { axis = 1; }
    driver->move_axis(axis, driver->get_axis_rate_range(axis).first);
    mount.set_system_status(6);  // parked
    poll_tick_until_read(clock, mount);
    REQUIRE(driver->get_at_park());
    const int starts = mount.count(":ST1#");
    require_alpaca_error([&] { driver->move_axis(axis, 0.0); }, AlpacaError::InvalidWhileParked);
    CHECK(mount.count(axis == 0 ? ":qR#" : ":qD#") == 1);
    CHECK(mount.count(":ST1#") == starts);
    CHECK_FALSE(driver->get_slewing());
    driver->set_connected(false);
}

// ── PulseGuide ───────────────────────────────────────────────────────────────────────────────────────────────────

// The Dec polarity (dec_guide_inverted_, always true) swaps North and South on pier side 0, and pier side 1 swaps
// them back: North is :ZC on side 0 and :ZE on side 1.
TEST_CASE("iOptron telescope - a North pulse sends the Dec command of the pier side",
          "[ioptron][telescope][unit][fake][pulse-guide]") {
    FakeIoptronMount mount("0025", /*landing_ra_error_arcsec=*/0.0);
    mount.set_pier_side(0);
    FakeTaskClock clock;
    auto driver = connected_driver(mount, clock);
    age_past_connect_grace(clock);
    driver->pulse_guide(0, 100);
    CHECK(mount.count(":ZC00100#") == 1);
    CHECK(mount.count(":ZE") == 0);

    mount.set_pier_side(1);
    advance_polling(clock, seconds(2));  // past the pulse; the poll samples side 1
    driver->pulse_guide(0, 100);
    CHECK(mount.count(":ZE00100#") == 1);
    CHECK(mount.count(":ZC") == 1);
    driver->set_connected(false);
}

// The read right after a pulse serves the position the pulse is predicted to reach: South lowers Dec, West lowers RA.
TEST_CASE("iOptron telescope - South and West pulses predict the position in their own direction",
          "[ioptron][telescope][unit][fake][pulse-guide]") {
    FakeIoptronMount mount("0025", /*landing_ra_error_arcsec=*/0.0);
    mount.set_position(6.0, 10.0);
    FakeTaskClock clock;
    auto driver = connected_driver(mount, clock);
    age_past_connect_grace(clock);

    const double dec = driver->get_declination();
    REQUIRE(dec == Catch::Approx(10.0).margin(1e-6));
    driver->pulse_guide(1, 1000);  // South
    CHECK(driver->get_declination() == Catch::Approx(dec - kHalfGuideRate).margin(1e-9));

    advance_polling(clock, seconds(5));  // past every window of the pulse
    const double ra = driver->get_right_ascension();
    REQUIRE(ra == Catch::Approx(6.0).margin(1e-6));
    driver->pulse_guide(3, 1000);  // West
    CHECK(driver->get_right_ascension() == Catch::Approx(ra - kHalfGuideRate / 15.0).margin(1e-9));
    driver->set_connected(false);
}

// No Declination read since Connect: the pulse's baseline is the polled frame's Dec.
TEST_CASE("iOptron telescope - a Dec pulse with no Declination read since Connect predicts from the polled Dec",
          "[ioptron][telescope][unit][fake][pulse-guide]") {
    FakeIoptronMount mount("0025", /*landing_ra_error_arcsec=*/0.0);
    mount.set_position(6.0, 10.0);
    FakeTaskClock clock;
    auto driver = connected_driver(mount, clock);
    age_past_connect_grace(clock);
    driver->pulse_guide(0, 1000);  // North
    CHECK(driver->get_declination() == Catch::Approx(10.0 + kHalfGuideRate).margin(1e-9));
    driver->set_connected(false);
}

// #3921: the client read RA and Dec, then the mount moved (a slew, say) and the poll sampled it. A pulse starts from
// the polled position, on both axes, not from the one the client read before the move.
TEST_CASE("iOptron telescope - a pulse starts from the polled position, not the one the client last read",
          "[ioptron][telescope][unit][fake][pulse-guide]") {
    FakeIoptronMount mount("0025", /*landing_ra_error_arcsec=*/0.0);
    mount.set_position(6.0, 10.0);
    FakeTaskClock clock;
    auto driver = connected_driver(mount, clock);
    age_past_connect_grace(clock);
    REQUIRE(driver->get_right_ascension() == Catch::Approx(6.0).margin(1e-6));
    REQUIRE(driver->get_declination() == Catch::Approx(10.0).margin(1e-6));

    mount.set_position(6.5, 11.0);
    advance_polling(clock, seconds(1));  // the poll samples the move
    double ra = 6.5;
    double dec = 11.0;
    SECTION("East") {
        driver->pulse_guide(2, 1000);
        ra += kHalfGuideRate / 15.0;
    }
    SECTION("North") {
        driver->pulse_guide(0, 1000);
        dec += kHalfGuideRate;
    }
    CHECK(driver->get_right_ascension() == Catch::Approx(ra).margin(1e-9));
    CHECK(driver->get_declination() == Catch::Approx(dec).margin(1e-9));
    driver->set_connected(false);
}

// ── Tracking around MoveAxis ─────────────────────────────────────────────────────────────────────────────────────

// Each jog session takes the Tracking state it finds and restores it when both axes stop; Tracking reads the
// restored state at once, whatever the poll sampled during the jog.
TEST_CASE("iOptron telescope - each MoveAxis session restores the Tracking it found",
          "[ioptron][telescope][unit][fake][moveaxis][tracking]") {
    FakeIoptronMount mount("0025", /*landing_ra_error_arcsec=*/0.0);
    mount.set_system_status(1);
    FakeTaskClock clock;
    auto driver = connected_driver(mount, clock);
    idle_move_axis_caps(*driver, clock);
    age_past_connect_grace(clock);
    const double rate = driver->get_axis_rate_range(0).first;

    driver->move_axis(0, rate);  // tracking on
    mount.set_system_status(0);  // the firmware reports tracking off during the jog
    advance_polling(clock, seconds(1));
    REQUIRE_FALSE(driver->get_tracking());
    driver->move_axis(0, 0.0);
    CHECK(mount.count(":ST1#") == 1);
    CHECK(driver->get_tracking());  // the restored state, before any poll

    advance_polling(clock, seconds(3));  // past the read-back window: the mount reads tracking off
    REQUIRE_FALSE(driver->get_tracking());
    driver->move_axis(0, rate);
    driver->move_axis(0, 0.0);
    CHECK(mount.count(":ST0#") == 1);
    CHECK(mount.count(":ST1#") == 1);
    driver->set_connected(false);
}

TEST_CASE("iOptron telescope - a jog after AbortSlew takes the Tracking state anew",
          "[ioptron][telescope][unit][fake][moveaxis][tracking]") {
    FakeIoptronMount mount("0025", /*landing_ra_error_arcsec=*/0.0);
    mount.set_system_status(1);
    FakeTaskClock clock;
    auto driver = connected_driver(mount, clock);
    idle_move_axis_caps(*driver, clock);
    age_past_connect_grace(clock);
    const double rate = driver->get_axis_rate_range(0).first;

    driver->move_axis(0, rate);  // tracking on
    driver->abort_slew();        // restores it
    CHECK(mount.count(":ST1#") == 1);
    mount.set_system_status(0);
    advance_polling(clock, seconds(3));
    REQUIRE_FALSE(driver->get_tracking());

    driver->move_axis(0, rate);  // tracking off now
    driver->move_axis(0, 0.0);
    CHECK(mount.count(":ST0#") == 1);
    CHECK(mount.count(":ST1#") == 1);
    driver->set_connected(false);
}

// A restore that failed (the :ST1# did not reach the mount) keeps the state from before the first jog: the next jog
// restores it. A Tracking write while both axes are idle replaces it.
TEST_CASE("iOptron telescope - a jog after a failed Tracking restore keeps the state from before the first jog",
          "[ioptron][telescope][unit][fake][moveaxis][tracking][command-write-error]") {
    FakeIoptronMount mount("0025", /*landing_ra_error_arcsec=*/0.0);
    mount.set_system_status(1);
    FakeTaskClock clock;
    auto driver = connected_driver(mount, clock);
    idle_move_axis_caps(*driver, clock);
    age_past_connect_grace(clock);
    const double rate = driver->get_axis_rate_range(0).first;

    driver->move_axis(0, rate);  // tracking on
    {
        alpacacore::test::SendFaultGuard<io::iOptronProtocolWrapper> fault(
            EHOSTUNREACH, [](const std::string& cmd) { return cmd == ":ST1#"; });
        fault.arm();
        CHECK(error_code_of([&] { driver->move_axis(0, 0.0); }) != 0);
        CHECK(fault.failed() == 1);
    }
    REQUIRE(driver->get_connected());
    mount.set_system_status(0);
    advance_polling(clock, seconds(3));
    REQUIRE_FALSE(driver->get_tracking());

    SECTION("the next jog restores the state from before the first") {
        driver->move_axis(0, rate);
        driver->move_axis(0, 0.0);
        CHECK(mount.count(":ST1#") == 1);
        CHECK(mount.count(":ST0#") == 0);
    }
    SECTION("a Tracking write while idle replaces it") {
        driver->set_tracking(false);
        REQUIRE(mount.count(":ST0#") == 1);
        driver->move_axis(0, rate);
        driver->move_axis(0, 0.0);
        CHECK(mount.count(":ST0#") == 2);
        CHECK(mount.count(":ST1#") == 0);
    }
    driver->set_connected(false);
}

TEST_CASE("iOptron telescope - a jog after a Connect over a lost link takes the Tracking state anew",
          "[ioptron][telescope][unit][fake][moveaxis][tracking][link-lost]") {
    FakeIoptronMount mount("0012", /*landing_ra_error_arcsec=*/0.0);
    mount.set_system_status(1);
    FakeTaskClock clock;
    auto driver = connected_driver(mount, clock);
    idle_move_axis_caps(*driver, clock);
    const double rate = driver->get_axis_rate_range(0).first;

    driver->move_axis(0, rate);  // tracking on
    lose_link_by_stale_fault(*driver, clock, mount);
    mount.set_system_status(0);
    const auto poll = record_poll_thread(*driver);
    driver->set_connected(true);  // over the lost link: its first command stops the jog
    REQUIRE(driver->get_connected());
    wait_for_ioptron_connect_parked(clock);
    // This Connect parks three tasks (the poll, the clock-sync body and the relink stop's check), so the count of two
    // can pass before the poll parks. The 5 s steps below then all passed the poll by, its connect frame aged past
    // util::kLinkStalenessBound, and the getter read the link lost (#3149).
    REQUIRE(clock.wait_for_waiter_thread(poll->load(), seconds(5)));
    age_past_connect_grace(clock);
    REQUIRE_FALSE(driver->get_tracking());
    const int st1 = mount.count(":ST1#");

    driver->move_axis(0, rate);  // tracking off now
    driver->move_axis(0, 0.0);
    CHECK(mount.count(":ST0#") == 1);
    CHECK(mount.count(":ST1#") == st1);
    driver->set_connected(false);
}

// ── Connect ──────────────────────────────────────────────────────────────────────────────────────────────────────

// A Connect over a lost link ends the dead session first: when its open then fails, the driver is down, not a session
// over a closed port.
TEST_CASE("iOptron telescope - a Connect over a lost link that fails at the open leaves the driver disconnected",
          "[ioptron][telescope][unit][fake][link-lost]") {
    FakeTaskClock clock;
    RelinkPort port;
    PtyIoptronMount mount;
    port.point_at(mount.slave_path());
    auto driver = make_driver(serial_endpoint(port.path()), clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    wait_for_ioptron_connect_parked(clock);

    mount.unplug_on([](const std::string& cmd) { return cmd.rfind(":GEP#", 0) == 0; });
    require_alpaca_error([&] { driver->sync_to_coordinates(12.0, 20.0); }, AlpacaError::NotConnected);
    REQUIRE_FALSE(driver->get_connected());

    port.point_nowhere();
    CHECK_THROWS_AS(driver->set_connected(true), alpacacore::AlpacaException);
    CHECK_FALSE(driver->get_connected());
    CHECK(driver->get_supported_actions().empty());
    // Not connected, the state a Disconnect leaves; not a session whose link is lost.
    for (const auto& call :
         std::vector<std::function<void()>>{[&] { (void)driver->get_tracking(); }, [&] { driver->abort_slew(); }}) {
        std::string message;
        CHECK(error_code_of(call, &message) == AlpacaError::NotConnected);
        CHECK(message == "Not connected to mount");
    }
    driver->set_connected(false);
}

// A wrapper that refuses before it records a reason (no port configured) leaves no ": " dangling on the message.
TEST_CASE("iOptron telescope - a failed Connect with no wrapper reason ends its message after the mount",
          "[ioptron][telescope][unit][fake][connect]") {
    {
        // A successful open clears any reason an earlier case left in the shared wrapper.
        FakeIoptronMount mount("0025", /*landing_ra_error_arcsec=*/0.0);
        FakeTaskClock clock;
        auto driver = connected_driver(mount, clock);
        driver->set_connected(false);
    }
    auto driver = io::create_ioptron_telescope(0, serial_endpoint(""));
    std::string message;
    CHECK(error_code_of([&] { driver->set_connected(true); }, &message) != 0);
    CAPTURE(message);
    CHECK(contains(message, "Failed to connect to iOptron mount"));
    CHECK_FALSE(contains(message, "mount: "));
    CHECK_FALSE(driver->get_connected());
}

// The connect's INFO line names the model and its code, or says the model is unknown (a code the driver does not
// know has no name).
TEST_CASE("iOptron telescope - the connect log names the mount model or says it is unknown",
          "[ioptron][telescope][unit][fake][connect]") {
    const bool known = GENERATE(true, false);
    CAPTURE(known);
    std::mutex mutex;
    std::vector<std::string> lines;
    alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Info,
                                       [&](alpacacore::logging::LogLevel, std::string_view message) {
                                           std::lock_guard<std::mutex> lock(mutex);
                                           lines.emplace_back(message);
                                       });
    FakeIoptronMount mount(known ? "0025" : "9999", /*landing_ra_error_arcsec=*/0.0);
    FakeTaskClock clock;
    auto driver = connected_driver(mount, clock);
    driver->set_connected(false);
    const std::string expected =
        known ? "Connected to HEM27 (0025) over Network" : "Connected to unknown model over Network";
    std::lock_guard<std::mutex> lock(mutex);
    CHECK(std::count(lines.begin(), lines.end(), expected) == 1);
}

// Issue #2760, #3348: the stop a reconnect sends for the motion left running is checked like AbortSlew's, and the
// check starts as the Connect returns, not at the next poll.
TEST_CASE("iOptron telescope - the stop check of a relink stop starts as the Connect returns",
          "[ioptron][telescope][unit][fake][link-lost][goto-safety]") {
    FakeIoptronMount mount("0012", /*landing_ra_error_arcsec=*/0.0);
    mount.set_system_status(1);
    FakeTaskClock clock;
    auto driver = connected_driver(mount, clock);
    idle_move_axis_caps(*driver, clock);
    std::atomic<int> checks{0};
    io::seams_for_testing(*driver).stop_verify_spawn.set([&](std::function<void()> body) {
        ++checks;
        return std::thread(std::move(body));
    });
    driver->move_axis(0, driver->get_axis_rate_range(0).first);
    lose_link_by_stale_fault(*driver, clock, mount);
    REQUIRE(checks.load() == 0);

    const auto sent = mount.commands().size();
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    REQUIRE(mount.commands().size() > sent);
    CHECK(mount.commands()[sent] == ":Q#");
    CHECK(checks.load() == 1);  // no clock step yet: no poll has run since the Connect
    driver->set_connected(false);
}

// ── Host clock ───────────────────────────────────────────────────────────────────────────────────────────────────

namespace {

// The ":GUT#" reply for a mount clock at `utc` (sign, timezone, DST, then UTC ms since J2000).
std::string gut_reply_for(std::chrono::system_clock::time_point utc) {
    const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                        utc - std::chrono::system_clock::time_point(std::chrono::seconds(946728000)))
                        .count();
    char text[32];
    std::snprintf(text, sizeof text, "+0000%013lld#", static_cast<long long>(ms));
    return text;
}

const auto kStaleHost = std::chrono::system_clock::time_point(seconds(1795079157));
const auto kRealHost = std::chrono::system_clock::time_point(seconds(1795103664));
const auto kMountPowerUp = std::chrono::system_clock::time_point(seconds(1483272042));
const alpacacore::util::HostClockEvent kStepped{alpacacore::util::HostClockEvent::Kind::Stepped,
                                                milliseconds(24507000)};

// The iOptron log lines with their level, for the case's lifetime.
class LeveledLog {
public:
    LeveledLog()
        : sink_(alpacacore::logging::LogLevel::Trace, [this](alpacacore::logging::LogLevel level, std::string_view m) {
              std::lock_guard<std::mutex> lock(mutex_);
              lines_.emplace_back(level, std::string(m));
          }) {}
    int count(alpacacore::logging::LogLevel level, const std::string& text) {
        std::lock_guard<std::mutex> lock(mutex_);
        return static_cast<int>(std::count_if(lines_.begin(), lines_.end(), [&](const auto& line) {
            return line.first == level && line.second.find(text) != std::string::npos;
        }));
    }
    bool contains(const std::string& text) {
        std::lock_guard<std::mutex> lock(mutex_);
        return std::any_of(lines_.begin(), lines_.end(),
                           [&](const auto& line) { return line.second.find(text) != std::string::npos; });
    }

private:
    std::mutex mutex_;
    std::vector<std::pair<alpacacore::logging::LogLevel, std::string>> lines_;
    alpacacore::test::CaseLogSink sink_;
};

// A mount whose connect syncs the site and clock (the clock-sync body), with the poll paused. The clock-sync UTC hook
// counts the body's finished passes.
struct ClockSyncRig {
    alpacacore::test::CaseWatchdog watchdog{seconds(60)};
    FakeIoptronMount mount{"0036", 0.0};
    FakeTaskClock clock;
    std::atomic<long long> host_s{std::chrono::duration_cast<seconds>(kStaleHost.time_since_epoch()).count()};
    std::atomic<int> passes{0};
    std::unique_ptr<TelescopeDriver> driver;

    void build() {
        REQUIRE(mount.ok());
        mount.set_utc_reply(gut_reply_for(kMountPowerUp));
        driver = io::create_ioptron_telescope_with_site(0, tcp_endpoint(mount.port()), -33.856784, 151.215297,
                                                        std::nullopt, true, clock);
        io::set_state_poll_paused_for_testing(*driver, true);
        io::set_host_utc_source_for_testing(
            *driver, [this] { return std::chrono::system_clock::time_point(seconds(host_s.load())); });
        io::seams_for_testing(*driver).clock_sync_utc.set([this](bool after_send) {
            if (after_send) ++passes;
        });
    }
    // Connect, then let the connect's clock-sync body run its pass.
    void connect_and_sync() {
        const int before = passes.load();
        driver->set_connected(true);
        REQUIRE(driver->get_connected());
        finish_pass(before);
    }
    void finish_pass(int before) {
        REQUIRE(clock.wait_for_waiters(2, seconds(5)));
        clock.advance(milliseconds(250));
        REQUIRE(wait_until([&] { return passes.load() == before + 1; }));
        REQUIRE(wait_until([&] { return !io::clock_sync_running_for_testing(*driver); }));
    }
};

}  // namespace

// Issue #2480: every connection's first clock decision on an untrusted host clock is a WARN, not only the first
// connection's.
TEST_CASE("iOptron telescope - an untrusted host clock warns once on each connection",
          "[ioptron][telescope][unit][utcdate][taskclock]") {
    alpacacore::test::HostClockTrustGuard untrusted(false);
    LeveledLog log;
    ClockSyncRig rig;
    rig.build();
    rig.connect_and_sync();
    CHECK(log.count(alpacacore::logging::LogLevel::Warn, "Host clock is not trusted") == 1);
    rig.driver->set_connected(false);
    rig.connect_and_sync();
    CHECK(log.count(alpacacore::logging::LogLevel::Warn, "Host clock is not trusted") == 2);
    rig.driver->set_connected(false);
}

// Issue #2419: a Connect decides on the host clock itself, so a change stored while it held transition_mutex_ is
// dropped and the Connect's own clock pass runs, not a host clock re-sync in its place. The two differ for a client
// UTCDate write made before the pass: the connect's pass still sends :SUT (it compares at publication only, #1780),
// a re-sync leaves the client's time. The Connect here runs over a lost link, where the driver still reads as
// published, so the change is stored.
TEST_CASE("iOptron telescope - a host clock change during a Connect over a lost link starts no re-sync",
          "[ioptron][telescope][unit][utcdate][taskclock][link-lost]") {
    alpacacore::test::HostClockTrustGuard untrusted(false);
    LeveledLog log;
    ClockSyncRig rig;
    rig.build();
    rig.connect_and_sync();

    rig.mount.reset_link();  // the next exchange finds the connection gone
    require_alpaca_error([&] { rig.driver->sync_to_coordinates(0.0, 0.0); }, AlpacaError::NotConnected);
    REQUIRE_FALSE(rig.driver->get_connected());

    alpacacore::test::Latch held;
    io::seams_for_testing(*rig.driver).connected_entry.set([&] { held.block(); });
    const int before = rig.passes.load();
    std::thread client([&] { rig.driver->set_connected(true); });
    REQUIRE(held.wait_entered());
    rig.host_s.store(std::chrono::duration_cast<seconds>(kRealHost.time_since_epoch()).count());
    alpacacore::util::HostClockTrust::mark_set("test step");
    rig.driver->on_host_clock_changed(kStepped);  // stored: the Connect holds transition_mutex_
    held.release();
    client.join();
    io::seams_for_testing(*rig.driver).connected_entry.set({});
    REQUIRE(rig.driver->get_connected());

    rig.driver->set_utc_date(kRealHost + seconds(60));  // the client's write, before the pass runs
    const int suts = rig.mount.count(":SUT");
    rig.finish_pass(before);
    CHECK(rig.mount.count(":SUT") == suts + 1);
    CHECK_FALSE(log.contains("a client wrote UTCDate since"));
    rig.driver->set_connected(false);
}

// ── Park and FindHome ────────────────────────────────────────────────────────────────────────────────────────────

// The wedged-park handling (the zero-distance pre-check and the finalizer's park position read) is the HAE29C's.
TEST_CASE("iOptron telescope - a Park on a mount without the HAE29C quirk reads no park position",
          "[ioptron][telescope][unit][fake][park]") {
    FakeIoptronMount mount("0025", /*landing_ra_error_arcsec=*/0.0);
    mount.set_system_status(1);
    mount.set_alt_az(0.0, 0.0);  // both reads would answer: the mount sits at its park position
    mount.set_park_position_reply("00000000000000000#");
    FakeTaskClock clock;
    auto driver = connected_driver(mount, clock);
    age_past_connect_grace(clock);
    driver->park();
    CHECK(mount.count(":MP1#") == 1);
    CHECK(mount.count(":GPC#") == 0);
    CHECK(mount.count(":ST0#") == 0);  // no zero-distance finalize
    driver->set_connected(false);
}

TEST_CASE("iOptron telescope - an HAE29C Park at its park position sends the tracking-off at once",
          "[ioptron][telescope][unit][fake][park]") {
    FakeIoptronMount mount("0036", /*landing_ra_error_arcsec=*/0.0);
    mount.set_system_status(1);
    mount.set_alt_az(0.0, 0.0);
    mount.set_park_position_reply("00000000000000000#");  // park position: Alt 0, Az 0
    FakeTaskClock clock;
    auto driver = connected_driver(mount, clock);
    age_past_connect_grace(clock);
    driver->park();
    CHECK(mount.count(":MP1#") == 1);
    CHECK(mount.count(":ST0#") == 1);
    driver->set_connected(false);
}

// The park position could not be read after :MP1#, so the finalizer has no target and never sends :ST0#, even with
// the mount reading slewing at Alt 0, Az 0.
TEST_CASE("iOptron telescope - an HAE29C Park whose park position cannot be read leaves the finalizer idle",
          "[ioptron][telescope][unit][fake][park]") {
    FakeIoptronMount mount("0036", /*landing_ra_error_arcsec=*/0.0);
    mount.set_system_status(1);
    mount.set_alt_az(0.0, 0.0);  // :GPC# keeps its unparseable "0#"
    FakeTaskClock clock;
    auto driver = connected_driver(mount, clock);
    age_past_connect_grace(clock);
    driver->park();
    REQUIRE(mount.count(":MP1#") == 1);
    mount.set_system_status(2);  // wedged in slewing
    advance_polling(clock, seconds(8));
    CHECK(mount.count(":ST0#") == 0);
    driver->set_connected(false);
}

// A new connection starts with no wedged park to finalize: a mount that reads slewing at the last session's park
// position gets no :ST0#.
TEST_CASE("iOptron telescope - a reconnect after an HAE29C Park leaves the finalizer idle",
          "[ioptron][telescope][unit][fake][park]") {
    FakeIoptronMount mount("0036", /*landing_ra_error_arcsec=*/0.0);
    mount.set_system_status(1);
    mount.set_alt_az(0.0, 0.0);
    mount.set_park_position_reply("00000000000000000#");
    FakeTaskClock clock;
    auto driver = connected_driver(mount, clock);
    age_past_connect_grace(clock);
    driver->park();
    REQUIRE(mount.count(":ST0#") == 1);  // the zero-distance finalize
    mount.set_system_status(6);
    advance_polling(clock, seconds(2));
    REQUIRE(driver->get_at_park());
    driver->set_connected(false);

    mount.set_system_status(2);  // a handset slew
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    wait_for_ioptron_connect_parked(clock);
    advance_polling(clock, seconds(3));
    CHECK(mount.count(":ST0#") == 1);
    driver->set_connected(false);
}

TEST_CASE("iOptron telescope - FindHome on a mount already at home leaves AtHome true",
          "[ioptron][telescope][unit][fake][home]") {
    FakeIoptronMount mount("0025", /*landing_ra_error_arcsec=*/0.0);  // :MH#, no zero search
    mount.set_system_status(7);
    FakeTaskClock clock;
    auto driver = connected_driver(mount, clock);
    age_past_connect_grace(clock);
    REQUIRE(driver->get_at_home());
    driver->find_home();
    CHECK(mount.count(":MH#") == 0);
    CHECK(driver->get_at_home());
    driver->set_connected(false);
}

// ── AbortSlew on a latched fault ─────────────────────────────────────────────────────────────────────────────────

// #728: AbortSlew under a latched fault sends its stop and skips the parked check, so a frame that still says parked
// raises no InvalidWhileParked.
TEST_CASE("iOptron telescope - AbortSlew on a latched fault skips the parked check",
          "[ioptron][telescope][unit][fake][fault]") {
    FakeIoptronMount mount("0025", /*landing_ra_error_arcsec=*/0.0);
    mount.set_system_status(6);  // parked
    FakeTaskClock clock;
    auto driver = connected_driver(mount, clock);
    age_past_connect_grace(clock);
    REQUIRE(driver->get_at_park());
    mount.set_fail_reads(true);
    for (int i = 0; i < 3; ++i) poll_tick_until_read(clock, mount);
    REQUIRE_FALSE(driver->get_link_fault().empty());
    const int stops = mount.count(":Q#");
    REQUIRE_NOTHROW(driver->abort_slew());  // the frame, 750 ms old, still says parked
    CHECK(mount.count(":Q#") == stops + 1);
    mount.set_fail_reads(false);
    driver->set_connected(false);
}

// ── TrackingRate write-through ───────────────────────────────────────────────────────────────────────────────────

// Decision 0010 rule 4: the written rate goes into the frame, so it is served past the 2 s read-back window until a
// poll reads the mount again (the poll is paused here).
TEST_CASE("iOptron telescope - a TrackingRate write is served from the frame until a poll reads the mount",
          "[ioptron][telescope][unit][fake][polled]") {
    FakeIoptronMount mount("0025", /*landing_ra_error_arcsec=*/0.0);
    FakeTaskClock clock;
    auto driver = connected_driver(mount, clock);
    io::set_state_poll_paused_for_testing(*driver, true);
    driver->set_tracking_rate(2);
    REQUIRE(mount.count(":RT2#") == 1);
    clock.advance(seconds(3));
    CHECK(driver->get_tracking_rate() == 2);
    driver->set_connected(false);
}

// ── GOTO settle trim ─────────────────────────────────────────────────────────────────────────────────────────────

namespace {

// The ":GEP#" reply for a fixed position (whole 0.01 arcsec units), pier side 0.
std::string gep_reply(long long ra_units, long long dec_units) {
    char text[40];
    std::snprintf(text, sizeof text, "%c%08lld%09lld01#", dec_units < 0 ? '-' : '+',
                  dec_units < 0 ? -dec_units : dec_units, ra_units);
    return text;
}

int trim_pulses(const FakeIoptronMount& mount) { return mount.count(":ZQ") + mount.count(":ZS"); }

}  // namespace

// A trim the mount does not follow (the position reads 12 arcsec east whatever is pulsed) is retried up to
// kMaxSlewRefines (3) times, then the GOTO lands.
TEST_CASE("iOptron telescope - the GOTO settle trim stops after three pulses",
          "[ioptron][telescope][unit][fake][goto]") {
    FakeIoptronMount mount("0012", /*landing_ra_error_arcsec=*/12.0);
    mount.set_system_status(1);
    FakeTaskClock clock;
    auto driver = connected_driver(mount, clock);
    age_past_connect_grace(clock);
    goto_and_wait_landed(*driver, mount, 12.0, 20.0, 12.0);
    mount.set_position_reply(gep_reply(64800000 + 1200, 7200000));
    for (int i = 0; i < 160; ++i) poll_ticks(clock, 1);  // 40 s
    CHECK(trim_pulses(mount) == 3);
    CHECK_FALSE(driver->get_slewing());
    driver->set_connected(false);
}

// The trim runs for an error over 5 and under 120 arcsec: exactly 5 is on target and exactly 120 is no settle error.
TEST_CASE("iOptron telescope - no settle trim for an error of exactly 5 or 120 arcsec",
          "[ioptron][telescope][unit][fake][goto]") {
    const double error_arcsec = GENERATE(5.0, 120.0);
    CAPTURE(error_arcsec);
    FakeIoptronMount mount("0012", error_arcsec);
    mount.set_system_status(1);
    mount.set_position(6.0, 10.0);
    FakeTaskClock clock;
    auto driver = connected_driver(mount, clock);
    age_past_connect_grace(clock);
    goto_and_wait_landed(*driver, mount, 0.0, 20.0, error_arcsec);
    advance_polling(clock, seconds(5));
    poll_ticks(clock, 8);
    CHECK(trim_pulses(mount) == 0);
    CHECK_FALSE(driver->get_slewing());
    driver->set_connected(false);
}

// A guide rate of exactly 0.10 is valid: the trim's pulse length comes from it (12 arcsec at 0.1 x 15.041 arcsec/s is
// about 7.98 s), not from the 0.5 default (about 1.6 s).
TEST_CASE("iOptron telescope - a 0.10 guide rate sets the pulse length of the settle trim",
          "[ioptron][telescope][unit][fake][goto]") {
    FakeIoptronMount mount("0012", /*landing_ra_error_arcsec=*/12.0);
    mount.set_system_status(1);
    mount.set_guide_rate_reply("1010#");
    FakeTaskClock clock;
    auto driver = connected_driver(mount, clock);
    age_past_connect_grace(clock);
    goto_and_wait_landed(*driver, mount, 12.0, 20.0, 12.0);
    advance_polling(clock, seconds(5));
    poll_ticks(clock, 2);
    std::string trim;
    for (const auto& cmd : mount.commands()) {
        if (cmd.rfind(":ZQ", 0) == 0 || cmd.rfind(":ZS", 0) == 0) trim = cmd;
    }
    REQUIRE(trim.size() == 9);
    CAPTURE(trim);
    CHECK(std::stoi(trim.substr(3, 5)) > 7000);
    driver->set_connected(false);
}

// ── Async landing gate (#2396 AB-7) ──────────────────────────────────────────────────────────────────────────────
//
// HEM27 (0025): no trim. The first gate sample is the first poll past the 5 s dispatch hold, the second one 500 ms
// later (two more ticks). Positions are whole 0.01 arcsec units, so the boundaries below are exact in double.

// Within 120 arcsec on both axes lands at the first sample; exactly 120 is within.
TEST_CASE("iOptron telescope - the landing gate lands a GOTO exactly 120 arcsec off at once",
          "[ioptron][telescope][unit][fake][goto-safety]") {
    const bool ra_axis = GENERATE(true, false);
    CAPTURE(ra_axis);
    FakeIoptronMount mount("0025", ra_axis ? 120.0 : 0.0);
    mount.set_system_status(1);
    mount.set_position(6.0, 10.0);
    FakeTaskClock clock;
    auto driver = connected_driver(mount, clock);
    age_past_connect_grace(clock);
    goto_and_wait_landed(*driver, mount, 0.0, 0.0, ra_axis ? 120.0 : 0.0);
    if (!ra_axis) mount.set_position(0.0, dec_of_units(12000));
    advance_polling(clock, seconds(5));
    CHECK_FALSE(driver->get_slewing());
    CHECK(slewing_failure(*driver).empty());
    driver->set_connected(false);
}

// A mount at rest more than 600 arcsec off did not land; exactly 600 is not more.
TEST_CASE("iOptron telescope - a GOTO at rest exactly 600 arcsec off lands",
          "[ioptron][telescope][unit][fake][goto-safety]") {
    const bool ra_axis = GENERATE(true, false);
    CAPTURE(ra_axis);
    FakeIoptronMount mount("0025", ra_axis ? 600.0 : 0.0);
    mount.set_system_status(1);
    mount.set_position(6.0, 10.0);
    FakeTaskClock clock;
    auto driver = connected_driver(mount, clock);
    age_past_connect_grace(clock);
    goto_and_wait_landed(*driver, mount, 0.0, 0.0, ra_axis ? 600.0 : 0.0);
    if (!ra_axis) mount.set_position(0.0, dec_of_units(60000));
    advance_polling(clock, seconds(5));
    REQUIRE(driver->get_slewing());  // first sample
    poll_ticks(clock, 2);
    CHECK(slewing_failure(*driver).empty());
    CHECK_FALSE(driver->get_slewing());
    driver->set_connected(false);
}

// Two samples agree only when they differ by less than 30 arcsec on each axis; exactly 30 is a move.
TEST_CASE("iOptron telescope - two landing samples exactly 30 arcsec apart are not stable",
          "[ioptron][telescope][unit][fake][goto-safety]") {
    const bool ra_axis = GENERATE(true, false);
    CAPTURE(ra_axis);
    FakeIoptronMount mount("0025", /*landing_ra_error_arcsec=*/0.0);
    mount.set_system_status(1);
    mount.set_position(6.0, 10.0);
    FakeTaskClock clock;
    auto driver = connected_driver(mount, clock);
    age_past_connect_grace(clock);
    // RA: the target 300 arcsec east of RA 0, the samples at RA 0 and 30 arcsec. Dec: the samples 300 arcsec of RA
    // off the target, at Dec 0 and 30 arcsec.
    const double target_ra = ra_axis ? ra_of_units(30000) : 0.0;
    goto_and_wait_landed(*driver, mount, target_ra, 0.0, 0.0);
    mount.set_position(ra_axis ? 0.0 : ra_of_units(30000), 0.0);
    advance_polling(clock, seconds(5));
    REQUIRE(driver->get_slewing());  // first sample
    mount.set_position(ra_axis ? ra_of_units(3000) : ra_of_units(30000), ra_axis ? 0.0 : dec_of_units(3000));
    poll_ticks(clock, 2);
    CHECK(driver->get_slewing());  // moved 30 arcsec: not yet landed
    driver->set_connected(false);
}

// At Dec -60 an hour angle error counts half on the sky: 200 arcsec of RA is 100 on the sky, on target.
TEST_CASE("iOptron telescope - the landing gate measures the RA miss on the sky at the target Dec",
          "[ioptron][telescope][unit][fake][goto-safety]") {
    FakeIoptronMount mount("0025", /*landing_ra_error_arcsec=*/200.0);
    mount.set_system_status(1);
    FakeTaskClock clock;
    auto driver = connected_driver(mount, clock);
    age_past_connect_grace(clock);
    goto_and_wait_landed(*driver, mount, 12.0, -60.0, 200.0);
    advance_polling(clock, seconds(5));
    CHECK_FALSE(driver->get_slewing());
    driver->set_connected(false);
}

// A Dec-only miss of 360 arcsec is not on target: Slewing waits for a second sample.
TEST_CASE("iOptron telescope - a GOTO that rests off target in Dec only waits for a second sample",
          "[ioptron][telescope][unit][fake][goto-safety]") {
    FakeIoptronMount mount("0025", /*landing_ra_error_arcsec=*/0.0);
    mount.set_system_status(1);
    FakeTaskClock clock;
    auto driver = connected_driver(mount, clock);
    age_past_connect_grace(clock);
    goto_and_wait_landed(*driver, mount, 12.0, -60.0, 0.0);
    mount.set_position(12.0, -60.0 + 0.1);
    advance_polling(clock, seconds(5));
    CHECK(driver->get_slewing());
    poll_ticks(clock, 2);
    CHECK_FALSE(driver->get_slewing());
    CHECK(slewing_failure(*driver).empty());
    driver->set_connected(false);
}

// At Dec -60 a 40 arcsec RA move between samples is 20 on the sky: stable.
TEST_CASE("iOptron telescope - landing stability measures an RA move on the sky",
          "[ioptron][telescope][unit][fake][goto-safety]") {
    FakeIoptronMount mount("0025", /*landing_ra_error_arcsec=*/400.0);
    mount.set_system_status(1);
    FakeTaskClock clock;
    auto driver = connected_driver(mount, clock);
    age_past_connect_grace(clock);
    goto_and_wait_landed(*driver, mount, 12.0, -60.0, 400.0);
    advance_polling(clock, seconds(5));
    REQUIRE(driver->get_slewing());  // first sample: 200 arcsec on the sky
    mount.set_position(ra_of_units(64800000 + 44000), -60.0);
    poll_ticks(clock, 2);
    CHECK_FALSE(driver->get_slewing());
    CHECK(slewing_failure(*driver).empty());
    driver->set_connected(false);
}

// A 60 arcsec Dec move between samples is a move.
TEST_CASE("iOptron telescope - landing stability sees a Dec move", "[ioptron][telescope][unit][fake][goto-safety]") {
    FakeIoptronMount mount("0025", /*landing_ra_error_arcsec=*/0.0);
    mount.set_system_status(1);
    FakeTaskClock clock;
    auto driver = connected_driver(mount, clock);
    age_past_connect_grace(clock);
    goto_and_wait_landed(*driver, mount, 12.0, -60.0, 0.0);
    mount.set_position(12.0, -60.0 + 300.0 / 3600.0);
    advance_polling(clock, seconds(5));
    REQUIRE(driver->get_slewing());
    mount.set_position(12.0, -60.0 + 360.0 / 3600.0);
    poll_ticks(clock, 2);
    CHECK(driver->get_slewing());
    driver->set_connected(false);
}

// The far-miss failure names both misses: RA on the sky (0.1 h at Dec 20, 5074 arcsec) and Dec (0.5 degree).
TEST_CASE("iOptron telescope - a far-miss failure names the RA and Dec misses",
          "[ioptron][telescope][unit][fake][goto-safety]") {
    FakeIoptronMount mount("0025", /*landing_ra_error_arcsec=*/0.0);
    mount.set_system_status(1);
    FakeTaskClock clock;
    auto driver = connected_driver(mount, clock);
    age_past_connect_grace(clock);
    goto_and_wait_landed(*driver, mount, 12.0, 20.0, 0.0);
    mount.set_position(12.1, 20.5);
    advance_polling(clock, seconds(5));
    poll_ticks(clock, 2);
    const std::string failure = slewing_failure(*driver);
    CAPTURE(failure);
    CHECK(contains(failure, "the mount stopped 5074 arcsec (RA) and 1800 arcsec (Dec) from the target"));
    // The failed GOTO is over: AbortSlew clears the failure and turns no Tracking back on (#2000 is for a GOTO it
    // stops).
    const int tracking_writes = mount.count(":ST1#");
    driver->abort_slew();
    CHECK(slewing_failure(*driver).empty());
    CHECK(mount.count(":ST1#") == tracking_writes);
    driver->set_connected(false);
}

// The landing gate runs only for the async GOTO that armed it. An aborted async GOTO leaves its gate claim behind, and
// a synchronous GOTO arms none: the poll must not judge the synchronous one by the old GOTO's deadline, which has
// passed (it would stop the mount and fail the slew).
TEST_CASE("iOptron telescope - a synchronous GOTO after an aborted async GOTO is not judged by the old landing gate",
          "[ioptron][telescope][unit][fake][goto-safety]") {
    FakeIoptronMount mount("0025", /*landing_ra_error_arcsec=*/300.0);  // off the target, inside the far miss
    mount.set_system_status(1);
    FakeTaskClock clock;
    auto driver = connected_driver(mount, clock);
    age_past_connect_grace(clock);
    driver->slew_to_coordinates_async(12.0, 20.0);
    REQUIRE(wait_for_command(mount, ":MS1#", 1));
    driver->abort_slew();
    advance_polling(clock, seconds(120));  // past the aborted GOTO's deadline
    const int stops = mount.count(":Q#");

    std::atomic<bool> done{false};
    int code = -2;
    std::thread client([&] {
        code = alpacacore::test::worker_code_of([&] { driver->slew_to_coordinates(12.0, 20.0); });
        done = true;
    });
    for (int i = 0; i < 400 && !done.load(); ++i) {
        advance_polling(clock, milliseconds(250));
        std::this_thread::sleep_for(milliseconds(2));  // real time: the waiter thread has yet to park
    }
    client.join();
    CHECK(code == 0);
    CHECK(mount.count(":Q#") == stops);
    driver->set_connected(false);
}
