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

// Issue #3149, iOptron: cases that kill the Mull survivors of ioptron_telescope_driver.cpp lines 3841-5470 (the
// MoveAxis cap and jog floor, the wedged-park finalizer, the clock-sync body and its re-sync, the synchronous landing
// check, the Alt/Az conversion and the arrow speed table). Each case names the mutants it falsifies.

#include <alpacacore/alpaca_errors.h>
#include <alpacacore/telescope_driver.h>
#include <alpacacore/util/host_clock_trust.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/util/motion_guards.h>
#include <alpacacore/util/pointing.h>
#include <alpacacore/vendor/ioptron/ioptron_protocol_wrapper.h>
#include <alpacacore/vendor/ioptron/ioptron_telescope_driver.h>

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <ctime>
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
#include "fake_ioptron_mount.h"
#include "fake_mount_server.h"
#include "fake_task_clock.h"
#include "send_fault_guard.h"

namespace {

namespace io = alpacacore::vendor::ioptron;
namespace AlpacaError = alpacacore::AlpacaError;
using alpacacore::test::advance_polling;
using alpacacore::test::age_past_connect_grace;
using alpacacore::test::FakeIoptronMount;
using alpacacore::test::FakeTaskClock;
using alpacacore::test::require_alpaca_error;
using alpacacore::test::wait_until;
using namespace std::chrono_literals;

using FaultGuard = alpacacore::test::SendFaultGuard<io::iOptronProtocolWrapper>;

constexpr double kDegToRad = std::numbers::pi / 180.0;

io::ConnectionInfo endpoint(int port) {
    io::ConnectionInfo info;
    info.type = io::ConnectionType::Network;
    info.host = "127.0.0.1";
    info.tcp_port = port;
    return info;
}

// No configured site and no clock sync: the driver reads the site the fake stores, and the connect writes nothing.
std::unique_ptr<alpacacore::TelescopeDriver> hold_driver_at(int port, FakeTaskClock& clock) {
    auto driver = io::create_ioptron_telescope_with_site(0, endpoint(port), std::nullopt, std::nullopt, std::nullopt,
                                                         /*sync_time_on_connect=*/false, clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    alpacacore::test::wait_for_ioptron_connect_parked(clock);
    return driver;
}

std::unique_ptr<alpacacore::TelescopeDriver> hold_driver(FakeIoptronMount& mount, FakeTaskClock& clock) {
    return hold_driver_at(mount.port(), clock);
}

bool contains(const std::string& text, std::string_view part) { return text.find(part) != std::string::npos; }

// `n` poll periods on the task clock.
void poll_ticks(FakeTaskClock& clock, int n) {
    for (int i = 0; i < n; ++i) advance_polling(clock, 250ms);
}

// Steps the poll until the fake has received `command` `count` times or 40 periods have passed.
void poll_until_sent(FakeTaskClock& clock, FakeIoptronMount& mount, const std::string& command, int count = 1) {
    for (int i = 0; i < 40 && mount.count(command) < count; ++i) poll_ticks(clock, 1);
}

std::string slewing_failure(alpacacore::TelescopeDriver& driver) {
    try {
        (void)driver.get_slewing();
        return "";
    } catch (const alpacacore::AlpacaException& e) {
        return e.what();
    }
}

int count_since(const FakeIoptronMount& mount, std::size_t from, const std::string& prefix) {
    const auto sent = mount.commands();
    int n = 0;
    for (std::size_t i = from; i < sent.size(); ++i) {
        if (sent[i].rfind(prefix, 0) == 0) ++n;
    }
    return n;
}

std::string last_with_prefix(const FakeIoptronMount& mount, const std::string& prefix) {
    const auto sent = mount.commands();
    for (auto it = sent.rbegin(); it != sent.rend(); ++it) {
        if (it->rfind(prefix, 0) == 0) return *it;
    }
    return "";
}

// The newest thread of the motion bound watchdog or of a MoveAxis cap, from the slots' spawn seams.
struct MotionBoundThread {
    std::mutex mutex;
    std::thread::id id;
    void attach(alpacacore::TelescopeDriver& driver) {
        const auto spawn = [this](std::function<void()> body) {
            std::thread thread(std::move(body));
            std::lock_guard<std::mutex> lock(mutex);
            id = thread.get_id();
            return thread;
        };
        io::seams_for_testing(driver).motion_bound_watchdog_spawn.set(spawn);
        io::seams_for_testing(driver).move_axis_cap_spawn.set(spawn);
    }
    std::thread::id current() {
        std::lock_guard<std::mutex> lock(mutex);
        return id;
    }
};

// Starts (or renews) a jog and waits until its cap body waits on the task clock.
void jog(alpacacore::TelescopeDriver& driver, FakeTaskClock& clock, MotionBoundThread& cap, int axis, double rate) {
    driver.move_axis(axis, rate);
    REQUIRE(clock.wait_for_waiter_thread(cap.current(), std::chrono::seconds(5)));
}

bool wait_for_goto_dispatch(const FakeIoptronMount& mount, int before) {
    return wait_until([&] { return mount.count(":MS1#") > before; }, std::chrono::seconds(5));
}

// The iOptron log lines with their level, for the case's lifetime.
class IoptronLog {
public:
    IoptronLog() {
        alpacacore::logging::set_log_level(alpacacore::logging::LogLevel::Info);
        alpacacore::logging::set_log_sink(
            [this](alpacacore::logging::LogLevel, std::string_view component, std::string_view message) {
                if (component != "iOptron") return;
                std::lock_guard<std::mutex> lock(mutex_);
                lines_.emplace_back(message);
            });
    }
    ~IoptronLog() {
        alpacacore::logging::set_log_sink(previous_sink_);
        alpacacore::logging::set_log_level(previous_level_);
    }
    IoptronLog(const IoptronLog&) = delete;
    IoptronLog& operator=(const IoptronLog&) = delete;
    int count(const std::string& text) {
        std::lock_guard<std::mutex> lock(mutex_);
        return static_cast<int>(std::count_if(lines_.begin(), lines_.end(), [&](const std::string& line) {
            return line.find(text) != std::string::npos;
        }));
    }
    bool contains(const std::string& text) { return count(text) > 0; }

private:
    alpacacore::logging::LogSink previous_sink_ = alpacacore::logging::get_log_sink();
    alpacacore::logging::LogLevel previous_level_ = alpacacore::logging::get_log_level();
    std::mutex mutex_;
    std::vector<std::string> lines_;
};

// Runs `call` on its own thread while stepping the task clock, as a synchronous slew needs.
std::exception_ptr run_stepping_clock(FakeTaskClock& clock, const std::function<void()>& call) {
    auto done = std::async(std::launch::async, [&]() -> std::exception_ptr {
        try {
            call();
        } catch (...) {
            return std::current_exception();
        }
        return nullptr;
    });
    for (int i = 0; i < 2000 && done.wait_for(5ms) != std::future_status::ready; ++i) {
        advance_polling(clock, 500ms);
    }
    return done.get();
}

// iOptron wire units: 0.01 arcsec.
std::string signed_eight(long long v) {
    char b[32];
    std::snprintf(b, sizeof(b), "%c%08lld", v < 0 ? '-' : '+', v < 0 ? -v : v);
    return b;
}
std::string nine(long long v) {
    char b[32];
    std::snprintf(b, sizeof(b), "%09lld", v);
    return b;
}
// A ":GEP#" reply: Dec, RA, pier side 0, pointing 1.
std::string position_reply(double ra_hours, double dec_degrees) {
    return signed_eight(std::llround(dec_degrees * 360000.0)) + nine(std::llround(ra_hours * 15.0 * 360000.0)) + "01#";
}

}  // namespace

// ── The arrow speed table (arrow_speed_level_for_rate) ─────────────────────────────────────────────────────────

// Falsified by: ioptron_telescope_driver.cpp:4838 best_delta starting at 0, :4840 the loop starting at 1, ending at
// once (>= or a size of 0) or counting down, :4841 the delta taken as 0 or as a sum, :4842 '<' as '>=', :4843 or
// :4844 a best of 42, and :4847 best_index - 1: each sends another :SRn# for some rate.
TEST_CASE("iOptron telescope - each MoveAxis rate sends its own :SRn# arrow speed",
          "[ioptron][telescope][unit][fake][moveaxis][mutation]") {
    FakeIoptronMount mount("0036", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_position(10.0, 20.0);
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    MotionBoundThread cap;  // real cap bodies: each stop cancels its own, so no start waits on a stale one
    cap.attach(*driver);
    constexpr double kSidereal = 15.0 / 3600.0;
    const double rates[] = {kSidereal,         kSidereal * 2.0,   kSidereal * 8.0,
                            kSidereal * 16.0,  kSidereal * 64.0,  kSidereal * 128.,
                            kSidereal * 256.0, kSidereal * 512.0, 6.0};
    for (int level = 1; level <= 9; ++level) {
        CAPTURE(level);
        const auto before = mount.commands().size();
        driver->move_axis(0, rates[level - 1]);
        const auto sent = mount.commands();
        std::string speed;
        for (std::size_t i = before; i < sent.size(); ++i) {
            if (sent[i].rfind(":SR", 0) == 0 && sent[i].rfind(":SRA", 0) != 0) speed = sent[i];
        }
        CHECK(speed == ":SR" + std::to_string(level) + "#");
        driver->move_axis(0, 0.0);
    }
    driver->set_connected(false);
}

// ── The Alt/Az conversion (alt_az_to_ra_dec) ─────────────────────────────────────────────────────────────────────

namespace {

const auto kAltAzUtc = std::chrono::system_clock::from_time_t(1700000000);

struct SentTarget {
    double ra_hours;
    double dec_degrees;
};

SentTarget last_sent_target(const FakeIoptronMount& mount) {
    const std::string ra = last_with_prefix(mount, ":SRA");
    const std::string dec = last_with_prefix(mount, ":Sd");
    REQUIRE_FALSE(ra.empty());
    REQUIRE_FALSE(dec.empty());
    return {std::atoll(ra.substr(4, 9).c_str()) / (15.0 * 360000.0), std::atoll(dec.substr(3, 9).c_str()) / 360000.0};
}

// The Alt/Az of an RA/Dec at local sidereal time `lst` and latitude `lat`, both in degrees: the forward transform, so
// a case checks the driver's inverse against it rather than against a copy of the same arithmetic.
std::pair<double, double> alt_az_of(double ra_hours, double dec_degrees, double lst_hours, double lat_degrees) {
    const double ha = (lst_hours - ra_hours) * 15.0 * kDegToRad;
    const double dec = dec_degrees * kDegToRad;
    const double lat = lat_degrees * kDegToRad;
    const double sin_alt = std::sin(dec) * std::sin(lat) + std::cos(dec) * std::cos(lat) * std::cos(ha);
    const double alt = std::asin(std::clamp(sin_alt, -1.0, 1.0));
    double az = std::atan2(-std::cos(dec) * std::sin(ha),
                           std::sin(dec) * std::cos(lat) - std::cos(dec) * std::sin(lat) * std::cos(ha));
    if (az < 0.0) az += 2.0 * std::numbers::pi;
    return {alt / kDegToRad, az / kDegToRad};
}

// A driver whose site the fake stores at (`lat`, 170 E), stopped (an Alt/Az slew needs Tracking off), its clock pinned
// to kAltAzUtc; returns the RA/Dec SlewToAltAzAsync(alt, az) sends and the sidereal time it was sent at.
struct AltAzRig {
    FakeIoptronMount mount{"0025", 0.0};
    FakeTaskClock clock;
    std::unique_ptr<alpacacore::TelescopeDriver> driver;
    explicit AltAzRig(double lat) {
        REQUIRE(mount.ok());
        mount.set_gps(0, lat, 170.0);
        mount.set_system_status(0);
        mount.set_position(6.0, 0.0);
        driver = hold_driver(mount, clock);
        driver->set_utc_date(kAltAzUtc);
    }
    SentTarget slew(double alt, double az, double& lst) {
        const int before = mount.count(":MS1#");
        lst = driver->get_sidereal_time();  // the task clock stands still: the initiator converts at this time
        driver->slew_to_alt_az_async(alt, az);
        REQUIRE(wait_for_goto_dispatch(mount, before));
        const SentTarget sent = last_sent_target(mount);
        driver->abort_slew();
        return sent;
    }
    ~AltAzRig() {
        if (driver) driver->set_connected(false);
    }
};

}  // namespace

// Falsified by: ioptron_telescope_driver.cpp:4785 cos_alt / cos_lat, :4788 cos_dec as 0 or 42, :4791 either guard
// term as 0 or as '<=', :4792 sin_h without its minus, with / cos_alt or with sin(az) as 0, :4793 cos_h's division as
// a product, :4794 atan2 as 0, :4797 ha_hours as / 12 or * pi, :4798 the sidereal time as 0 or 42, and :4799 lst + ha
// or a wrapped 42: each sends an RA/Dec whose Alt/Az is not the one asked for.
TEST_CASE("iOptron telescope - SlewToAltAzAsync sends the RA/Dec of the Alt/Az it was given",
          "[ioptron][telescope][unit][fake][altaz][mutation]") {
    const std::pair<double, double> points[] = {{45.0, 90.0}, {30.0, 250.0}, {60.0, 10.0}, {20.0, 160.0}};
    for (const auto& [alt, az] : points) {
        CAPTURE(alt, az);
        AltAzRig rig(-40.0);  // a fresh, stopped mount for each GOTO
        double lst = 0.0;
        const SentTarget sent = rig.slew(alt, az, lst);
        const auto [got_alt, got_az] = alt_az_of(sent.ra_hours, sent.dec_degrees, lst, -40.0);
        CHECK(got_alt == Catch::Approx(alt).margin(1e-3));
        CHECK(std::abs(std::remainder(got_az - az, 360.0)) < 1e-3);
    }
}

// At a pole site cos(latitude) is under 1e-12, so the hour angle stays 0 and the RA sent is the sidereal time.
// Falsified by: ioptron_telescope_driver.cpp:4790 ha_rad starting at 1, :4791 the cos_lat guard as '<=' or with
// abs(cos_lat) as 42: the hour angle is then not 0.
TEST_CASE("iOptron telescope - SlewToAltAzAsync from a pole site sends the sidereal time as the RA",
          "[ioptron][telescope][unit][fake][altaz][mutation]") {
    AltAzRig rig(90.0);
    double lst = 0.0;
    const SentTarget sent = rig.slew(40.0, 90.0, lst);
    CHECK(std::abs(alpacacore::util::shortest_ra_delta_hours(sent.ra_hours, lst)) < 1e-4);
    CHECK(sent.dec_degrees == Catch::Approx(40.0).margin(1e-3));
}

// Alt 45 Az ~0 at latitude 45 is the celestial pole: sin(Dec) rounds to 1, cos(Dec) is under 1e-12, the hour angle
// stays 0 and the RA sent is the sidereal time.
// Falsified by: ioptron_telescope_driver.cpp:4791 abs(cos_dec) as 42: the guard then divides by cos(Dec) and the hour
// angle becomes -6 h.
TEST_CASE("iOptron telescope - SlewToAltAzAsync at the celestial pole sends the sidereal time as the RA",
          "[ioptron][telescope][unit][fake][altaz][mutation]") {
    AltAzRig rig(45.0);
    double lst = 0.0;
    const SentTarget sent = rig.slew(45.0, 1e-7, lst);
    CHECK(sent.dec_degrees == Catch::Approx(90.0).margin(1e-6));
    CHECK(std::abs(alpacacore::util::shortest_ra_delta_hours(sent.ra_hours, lst)) < 1e-4);
}

// ── The synchronous landing check (slew_target_reached_locked) ───────────────────────────────────────────────────

namespace {

// A synthetic site (the equator at Greenwich), no clock sync.
std::unique_ptr<alpacacore::TelescopeDriver> landing_driver(FakeIoptronMount& mount, FakeTaskClock& clock) {
    auto driver =
        io::create_ioptron_telescope_with_site(0, endpoint(mount.port()), 0.0, 0.0, std::nullopt, false, clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    return driver;
}

constexpr const char* kNotReached = "position stabilized but target not reached";

// The synchronous SlewToCoordinates(ra, dec) on a HEM27 (no GOTO trim), and how often it logged kNotReached.
int not_reached_logs(FakeIoptronMount& mount, double ra, double dec) {
    IoptronLog log;
    FakeTaskClock clock;
    auto driver = landing_driver(mount, clock);
    const std::exception_ptr error = run_stepping_clock(clock, [&] { driver->slew_to_coordinates(ra, dec); });
    CHECK_FALSE(error);
    CHECK(mount.count(":MS1#") == 1);
    driver->set_connected(false);
    return log.count(kNotReached);
}

}  // namespace

// Falsified by: ioptron_telescope_driver.cpp:4253 the RA delta as 42 (either call), :4254 the Dec delta as 42 or as a
// sum, and :4258 dec_arcsec > 60: an exact landing is then not "reached" and the wait falls back to three stable reads.
TEST_CASE("iOptron telescope - a synchronous GOTO that lands on its target is reached at the first read",
          "[ioptron][telescope][unit][fake][slewfailure][mutation]") {
    FakeIoptronMount mount("0025", 0.0);
    REQUIRE(mount.ok());
    CHECK(not_reached_logs(mount, 5.5, 20.0) == 0);
}

// Falsified by: ioptron_telescope_driver.cpp:4254 the Dec delta as 0 and :4256 dec_arcsec as a division: a Dec 70
// arcsec off is then "reached".
TEST_CASE("iOptron telescope - a synchronous GOTO 70 arcsec off in Dec is not reached but stabilizes",
          "[ioptron][telescope][unit][fake][slewfailure][mutation]") {
    FakeIoptronMount mount("0025", 0.0);
    REQUIRE(mount.ok());
    mount.set_position_reply(position_reply(5.5, 20.0 + 70.0 / 3600.0));
    CHECK(not_reached_logs(mount, 5.5, 20.0) == 1);
}

// 60 arcsec is exactly representable here (target 0, landing 6000 units of 0.01 arcsec), and is still "reached".
// Falsified by: ioptron_telescope_driver.cpp:4257 ra_arcsec < 60 and :4258 dec_arcsec < 60.
TEST_CASE("iOptron telescope - a synchronous GOTO exactly 60 arcsec off is reached",
          "[ioptron][telescope][unit][fake][slewfailure][mutation]") {
    SECTION("in RA") {
        FakeIoptronMount mount("0025", /*landing_ra_error_arcsec=*/60.0);
        REQUIRE(mount.ok());
        CHECK(not_reached_logs(mount, 0.0, 0.0) == 0);
    }
    SECTION("in Dec") {
        FakeIoptronMount mount("0025", 0.0);
        REQUIRE(mount.ok());
        mount.set_position_reply(signed_eight(6000) + nine(0) + "01#");
        CHECK(not_reached_logs(mount, 0.0, 0.0) == 0);
    }
}

// ── The HAE29C wedged-park finalizer (finalize_wedged_park_locked) ───────────────────────────────────────────────

namespace {

using TcpRig = alpacacore::test::PolledRig<FakeIoptronMount, alpacacore::TelescopeDriver>;
constexpr alpacacore::test::RigTiming kRigTiming{250ms, 3000ms, alpacacore::test::kIoptronConnectWaiters};

TcpRig make_tcp_rig() {
    return TcpRig(kRigTiming, [](FakeIoptronMount& mount, FakeTaskClock& clock) {
        return io::create_ioptron_telescope_with_site(0, endpoint(mount.port()), std::nullopt, std::nullopt,
                                                      std::nullopt, false, clock);
    });
}

void step(FakeTaskClock& clock) {
    clock.advance(250ms);
    static_cast<void>(clock.wait_for_woken_settled(3000ms));
}

// "AAAAAAAAZZZZZZZZZ#": the :GPC# park position in 0.01 arcsec.
std::string park_reply(double alt, double az) {
    return nine(std::llround(alt * 360000.0)).substr(1) + nine(std::llround(az * 360000.0)) + "#";
}

// A HAE29C rig parked at (park_alt, park_az) whose park slew has ended at (alt, az) with the firmware still reporting
// slewing; returns the :ST0# the poll sent over 24 polls.
int finalizer_stops(double park_alt, double park_az, double alt, double az) {
    auto rig = make_tcp_rig();
    auto& mount = rig.fake();  // HAE29C (0036)
    mount.set_alt_az(30.0, 200.0);
    mount.set_park_position_reply(park_reply(park_alt, park_az));
    mount.set_status_on_command(":ST0#", 6);
    static_cast<void>(rig.connect());
    REQUIRE(rig.driver().get_connected());
    age_past_connect_grace(rig.clock());
    REQUIRE_NOTHROW(rig.driver().park());
    mount.set_alt_az(alt, az);
    mount.set_system_status(2);
    const int stops = mount.count(":ST0#");
    for (int i = 0; i < 24; ++i) step(rig.clock());
    return mount.count(":ST0#") - stops;
}

}  // namespace

// Falsified by: ioptron_telescope_driver.cpp:4017 and :4018 the altitude or azimuth delta taken as a sum: a park
// position other than 0/0 is then never matched.
TEST_CASE("iOptron telescope - a wedged Park at a park position of Alt 30 Az 100 is finalized",
          "[ioptron][telescope][polled][park][mutation]") {
    CHECK(finalizer_stops(30.0, 100.0, 30.0, 100.0) == 1);
}

// Falsified by: ioptron_telescope_driver.cpp:4018 the azimuth delta as 0 (Az 150 then matches Az 100), and :4017 or
// :4018 '>= kEpsDeg' as '>' (exactly 0.01 degree off then matches).
TEST_CASE("iOptron telescope - a wedged Park that stopped off the park position is not finalized",
          "[ioptron][telescope][polled][park][mutation]") {
    SECTION("at the park altitude, 50 degrees off in azimuth") {
        CHECK(finalizer_stops(30.0, 100.0, 30.0, 150.0) == 0);
    }
    SECTION("exactly 0.01 degree off in altitude") { CHECK(finalizer_stops(0.0, 0.0, 0.01, 0.0) == 0); }
    SECTION("exactly 0.01 degree off in azimuth") { CHECK(finalizer_stops(0.0, 0.0, 0.0, 0.01) == 0); }
}

// Once the mount reads parked the finalizer is spent: a later "slewing" at the park position is not answered with
// another :ST0#.
// Falsified by: ioptron_telescope_driver.cpp:4005 and :4027 park_finalize_pending_ left armed (= 1) when a status
// reads parked, by itself or after the finalizer's :ST0#.
TEST_CASE("iOptron telescope - the wedged-park finalizer is spent once the mount reads parked",
          "[ioptron][telescope][polled][park][mutation]") {
    auto rig = make_tcp_rig();
    auto& mount = rig.fake();  // HAE29C (0036)
    mount.set_alt_az(30.0, 100.0);
    mount.set_park_position_reply(park_reply(0.0, 0.0));
    mount.set_status_on_command(":ST0#", 6);
    static_cast<void>(rig.connect());
    REQUIRE(rig.driver().get_connected());
    age_past_connect_grace(rig.clock());
    REQUIRE_NOTHROW(rig.driver().park());
    mount.set_alt_az(0.0, 0.0);
    const int stops = mount.count(":ST0#");
    SECTION("the mount reads parked by itself") {
        mount.set_system_status(6);
        for (int i = 0; i < 24; ++i) step(rig.clock());
        REQUIRE(mount.count(":ST0#") == stops);
    }
    SECTION("the finalizer's :ST0# parks it") {
        mount.set_system_status(2);
        for (int i = 0; i < 24 && mount.count(":ST0#") == stops; ++i) step(rig.clock());
        REQUIRE(mount.count(":ST0#") == stops + 1);
    }
    const int finalized = mount.count(":ST0#");
    mount.set_system_status(2);  // the firmware reads slewing again at the park position
    for (int i = 0; i < 8; ++i) step(rig.clock());
    CHECK(mount.count(":ST0#") == finalized);
}

// ── Seams and the auto-detect path ───────────────────────────────────────────────────────────────────────────────

// Falsified by: ioptron_telescope_driver.cpp:4758 and :5470 clock_sync_running_for_testing() reading false.
TEST_CASE("iOptron telescope - clock_sync_running_for_testing reads true while the clock-sync body runs",
          "[ioptron][telescope][unit][fake][taskclock][mutation]") {
    FakeIoptronMount mount("0036", 0.0);
    REQUIRE(mount.ok());
    FakeTaskClock clock;
    auto driver = io::create_ioptron_telescope(0, endpoint(mount.port()), clock);
    io::set_state_poll_paused_for_testing(*driver, true);
    alpacacore::test::Latch held;
    io::seams_for_testing(*driver).clock_sync_body.set([&] { held.block(); });
    driver->set_connected(true);
    REQUIRE(clock.wait_for_waiters(2, std::chrono::seconds(5)));
    clock.advance(250ms);
    REQUIRE(held.wait_entered());
    CHECK(io::clock_sync_running_for_testing(*driver));
    held.release();
    CHECK(wait_until([&] { return !io::clock_sync_running_for_testing(*driver); }));
    driver->set_connected(false);
}

// Falsified by: ioptron_telescope_driver.cpp:5243 the scan path's baud_rate = 115201.
TEST_CASE("iOptron telescope - a scanned serial mount is opened at 115200 baud",
          "[ioptron][telescope][unit][serial][mutation]") {
    struct Hooks {
        Hooks() {
            io::iOptronScanHooks hooks;
            hooks.enumerate_ports = [] {
                return std::vector<io::iOptronPortInfo>{{"/dev/fake-ioptron", "mount", "0012"}};
            };
            io::set_ioptron_scan_hooks_for_testing(std::move(hooks));
        }
        ~Hooks() { io::set_ioptron_scan_hooks_for_testing({}); }
    } hooks;
    const auto info = io::resolve_ioptron_serial_auto(0);
    CHECK(info.type == io::ConnectionType::Serial);
    CHECK(info.port_path == "/dev/fake-ioptron");
    CHECK(info.baud_rate == 115200);
}

// ── The async slew body ─────────────────────────────────────────────────────────────────────────────────────────

// Falsified by: ioptron_telescope_driver.cpp:4663 slew_in_progress_ left true (= 1) when the slew thread is refused.
TEST_CASE("iOptron telescope - a refused slew thread with no earlier failure leaves Slewing false",
          "[ioptron][telescope][unit][fake][async-motion][mutation]") {
    FakeIoptronMount mount("0025", 0.0);
    REQUIRE(mount.ok());
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    io::seams_for_testing(*driver).slew_spawn.set([](std::function<void()>) -> std::thread {
        throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
    });
    require_alpaca_error([&] { driver->slew_to_coordinates_async(12.0, 20.0); }, AlpacaError::DriverException);
    CHECK_FALSE(driver->get_slewing());
    CHECK(mount.count(":MS1#") == 0);
    driver->set_connected(false);
}

// Falsified by: ioptron_telescope_driver.cpp:4693 the failure recorded only when the body was stopped ('==' as '!='):
// a target write that fails is then not raised by Slewing.
TEST_CASE("iOptron telescope - an async GOTO whose target write fails is raised by Slewing",
          "[ioptron][telescope][unit][fake][async-motion][mutation]") {
    FakeIoptronMount mount("0025", 0.0);
    REQUIRE(mount.ok());
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    FaultGuard fault(EHOSTUNREACH, [](const std::string& command) { return command.starts_with(":SRA"); });
    fault.arm();
    driver->slew_to_coordinates_async(12.0, 20.0);
    REQUIRE(wait_until([&] { return fault.failed() == 1; }, std::chrono::seconds(5)));
    CHECK(wait_until([&] { return contains(slewing_failure(*driver), "SlewToCoordinatesAsync failed"); },
                     std::chrono::seconds(5)));
    CHECK(mount.count(":MS1#") == 0);
    fault.disarm();
    driver->abort_slew();
    driver->set_connected(false);
}

// ── The motion bound watchdog and the verified stops ─────────────────────────────────────────────────────────────

// Falsified by: ioptron_telescope_driver.cpp:3854 stop_motion_bound_watchdog() not cancelling and joining the slot.
TEST_CASE("iOptron telescope - a disconnect ends the motion bound watchdog of a GOTO in flight",
          "[ioptron][telescope][unit][fake][goto-safety][mutation]") {
    FakeIoptronMount mount("0012", 0.0);
    REQUIRE(mount.ok());
    mount.set_goto_tracks_off(true);  // the GOTO reads slewing until it is stopped
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    MotionBoundThread watchdog;
    watchdog.attach(*driver);
    driver->slew_to_coordinates_async(12.0, 20.0);
    REQUIRE(wait_for_goto_dispatch(mount, 0));
    REQUIRE(clock.wait_for_waiter_thread(watchdog.current(), std::chrono::seconds(5)));
    REQUIRE(io::motion_bound_watchdog_running_for_testing(*driver));
    driver->set_connected(false);
    CHECK_FALSE(io::motion_bound_watchdog_running_for_testing(*driver));
}

// Falsified by: ioptron_telescope_driver.cpp:3841 the separator taken as '' (last_slew_error_.empty() as true): the
// bound's text and the failed restore run together.
TEST_CASE("iOptron telescope - a GOTO bound stop whose Tracking restore fails joins the two texts with '; '",
          "[ioptron][telescope][unit][fake][goto-safety][mutation]") {
    FakeIoptronMount mount("0012", 0.0);
    REQUIRE(mount.ok());
    mount.set_system_status(1);
    mount.set_goto_tracks_off(true);
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    alpacacore::test::MotionWorker check;
    io::seams_for_testing(*driver).stop_verify_spawn.set(check.spawn());
    age_past_connect_grace(clock);
    MotionBoundThread watchdog;
    watchdog.attach(*driver);
    driver->set_tracking(true);
    driver->slew_to_coordinates_async(12.0, 20.0);
    REQUIRE(wait_for_goto_dispatch(mount, 0));
    REQUIRE(clock.wait_for_waiter_thread(watchdog.current(), std::chrono::seconds(5)));
    FaultGuard fault(EHOSTUNREACH, [](const std::string& command) { return command == ":ST1#"; });
    fault.arm();
    advance_polling(clock, std::chrono::seconds(77));
    REQUIRE(wait_until([&] { return mount.count(":Q#") == 1; }));
    REQUIRE(check.parked(clock));
    REQUIRE(advance_verify_until(clock,
                                 [&] { return contains(slewing_failure(*driver), "Tracking could not be restored"); }));
    const std::string failure = slewing_failure(*driver);
    INFO(failure);
    CHECK(contains(failure, "did not end within 77 s"));
    CHECK(contains(failure, "; Tracking could not be restored: "));
    fault.disarm();
    driver->abort_slew();
    driver->set_connected(false);
}

// A MoveAxis cap stop whose Tracking restore failed drops the tracking state it kept: the next jog keeps the state the
// mount reads then, and its stop restores that one.
// Falsified by: ioptron_telescope_driver.cpp:3987 tracking_state_before_move_ not reset after the failed restore: the
// next jog's stop then turns Tracking back on.
TEST_CASE("iOptron telescope - a jog after a cap stop whose Tracking restore failed restores its own tracking state",
          "[ioptron][telescope][unit][fake][moveaxis][mutation]") {
    FakeIoptronMount mount("0012", 0.0);
    REQUIRE(mount.ok());
    mount.set_system_status(1);  // tracking
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    age_past_connect_grace(clock);
    MotionBoundThread cap;
    cap.attach(*driver);
    jog(*driver, clock, cap, 0, driver->get_axis_rate_range(0).second);
    {
        FaultGuard fault(EHOSTUNREACH, [](const std::string& command) { return command == ":ST1#"; });
        fault.arm();
        advance_polling(clock, std::chrono::seconds(60));
        REQUIRE(wait_until([&] { return mount.count(":qR#") == 1; }));
        REQUIRE(advance_verify_until(
            clock, [&] { return contains(slewing_failure(*driver), "Tracking could not be restored"); }));
        REQUIRE(fault.failed() == 1);
    }
    mount.set_system_status(0);  // tracking is off now (the hand controller)
    poll_ticks(clock, 2);
    const auto before = mount.commands().size();
    jog(*driver, clock, cap, 0, driver->get_axis_rate_range(0).second);
    driver->move_axis(0, 0.0);
    CHECK(count_since(mount, before, ":ST1#") == 0);
    CHECK(count_since(mount, before, ":ST0#") == 1);
    driver->set_connected(false);
}

// The RA cap's stop check reads the status as stopped while the Dec axis jogs: the mount's "slewing" is the other
// axis's motion.
// Falsified by: ioptron_telescope_driver.cpp:3947 the other-axis branch of read_status dropped: the RA stop is then
// sent three times and not verified.
TEST_CASE("iOptron telescope - an RA cap stop is verified while the Dec axis still jogs",
          "[ioptron][telescope][unit][fake][moveaxis][mutation]") {
    FakeIoptronMount mount("0012", 0.0);
    REQUIRE(mount.ok());
    mount.set_system_status(1);
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    age_past_connect_grace(clock);
    MotionBoundThread cap;
    cap.attach(*driver);
    jog(*driver, clock, cap, 0, driver->get_axis_rate_range(0).second);
    advance_polling(clock, std::chrono::seconds(30));
    jog(*driver, clock, cap, 1, driver->get_axis_rate_range(1).second);
    mount.set_system_status(2);  // the Dec jog: the mount reports slewing
    advance_polling(clock, std::chrono::seconds(29));
    poll_until_sent(clock, mount, ":qR#");
    REQUIRE(mount.count(":qR#") == 1);
    poll_ticks(clock, 12);
    REQUIRE(clock.wait_for_woken_settled(std::chrono::seconds(5)));
    const std::string failure = slewing_failure(*driver);
    INFO(failure);
    CHECK(mount.count(":qR#") == 1);
    CHECK(contains(failure, "ran 60 s, the longest allowed"));
    CHECK_FALSE(contains(failure, alpacacore::util::kStopNotVerifiedText));
    CHECK(mount.count(":qD#") == 0);
    driver->abort_slew();
    driver->set_connected(false);
}

namespace {

// A fake whose ":GEP#" Dec gains `dec_step_units` (0.01 arcsec) on every read while drifting is on.
struct DecDriftServer {
    FakeIoptronMount mount{"0012", 0.0};
    std::atomic<bool> drifting{false};
    std::atomic<long long> offset{0};
    long long step_units = 0;
    alpacacore::test::FakeMountServer server{[this](const std::string& chunk) {
        std::string reply = mount.respond_to(chunk);
        if (chunk == ":GEP#" && drifting.load() && reply.size() == 21) {
            const long long dec = std::atoll(reply.substr(0, 9).c_str()) + offset.fetch_add(step_units) + step_units;
            reply = signed_eight(dec) + reply.substr(9);
        }
        return reply;
    }};
};

}  // namespace

// The cap's stop check compares the stopped axis's own coordinate: RA for axis 0, Dec for axis 1.
// Falsified by: ioptron_telescope_driver.cpp:3958 (axis 0 then reads {0, 0}) and :3959 (axis 1 then reads {0, 0}):
// the drifting coordinate is not compared and the stop verifies at once.
TEST_CASE("iOptron telescope - a cap stop whose axis still drifts is sent three times and not verified",
          "[ioptron][telescope][unit][fake][moveaxis][mutation]") {
    DecDriftServer fake;
    REQUIRE(fake.server.ok());
    fake.step_units = 10000;  // 100 arcsec a read
    fake.mount.set_system_status(1);
    FakeTaskClock clock;
    auto driver = hold_driver_at(fake.server.port(), clock);
    age_past_connect_grace(clock);
    MotionBoundThread cap;
    cap.attach(*driver);
    int axis = 0;
    std::string stop;
    SECTION("RA") {
        axis = 0;
        stop = ":qR#";
    }
    SECTION("Dec") {
        axis = 1;
        stop = ":qD#";
    }
    jog(*driver, clock, cap, axis, driver->get_axis_rate_range(axis).second);
    advance_polling(clock, std::chrono::seconds(59));
    if (axis == 0) {
        fake.mount.set_position_drift_per_read(100.0);
    } else {
        fake.drifting = true;
    }
    advance_polling(clock, std::chrono::seconds(2));
    REQUIRE(wait_until([&] { return fake.mount.count(stop) == 1; }));
    poll_ticks(clock, 16);
    REQUIRE(clock.wait_for_woken_settled(std::chrono::seconds(5)));
    CHECK(fake.mount.count(stop) == 3);
    CHECK(contains(slewing_failure(*driver), alpacacore::util::kStopNotVerifiedText));
    fake.mount.set_position_drift_per_read(0.0);
    fake.drifting = false;
    driver->abort_slew();
    driver->set_connected(false);
}

// ── The jog floor (jog_floor_crossed, refuse_jog_past_floor_locked, jog_altitude_locked) ────────────────────────────

namespace {

void at_north_pole(FakeIoptronMount& mount, double dec_degrees) {
    mount.set_gps(0, 90.0, 0.0);
    mount.set_position(6.0, dec_degrees);
}

// A lowering Dec jog stopped by the floor at Dec 9 under a 10 degree limit (latitude +90: the altitude is the Dec).
void floor_stop(alpacacore::TelescopeDriver& driver, FakeTaskClock& clock, FakeIoptronMount& mount,
                MotionBoundThread& cap, double below) {
    const double rate = driver.get_axis_rate_range(1).second;
    jog(driver, clock, cap, 1, -rate);
    poll_ticks(clock, 2);
    mount.set_position(6.0, below);
    poll_until_sent(clock, mount, ":qD#");
    poll_ticks(clock, 4);
    REQUIRE(clock.wait_for_woken_settled(std::chrono::seconds(5)));
    REQUIRE(mount.count(":qD#") == 1);
}

}  // namespace

// A change under one arcsecond is rounding: the floor keeps its last altitude, so a jog 0.2 arcsec above the limit
// that reads 0.2 arcsec below it is not yet a fall.
// Falsified by: ioptron_telescope_driver.cpp:3912 the rounding guard dropped (abs as 42, '-' as '+', or `last` as
// false): the 0.4 arcsec step is then a fall below the limit and the jog is stopped.
TEST_CASE("iOptron telescope - a jog floor step under one arcsecond is not a fall",
          "[ioptron][telescope][unit][fake][goto-safety][mutation]") {
    FakeIoptronMount mount("0036", 0.0);
    REQUIRE(mount.ok());
    mount.set_altitude_limit_reply("+10#");
    at_north_pole(mount, 15.0);
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    age_past_connect_grace(clock);
    MotionBoundThread cap;
    cap.attach(*driver);
    jog(*driver, clock, cap, 1, -driver->get_axis_rate_range(1).second);
    mount.set_position(6.0, 10.0 + 0.2 / 3600.0);
    poll_ticks(clock, 3);
    mount.set_position(6.0, 10.0 - 0.2 / 3600.0);
    poll_ticks(clock, 3);
    REQUIRE(clock.wait_for_woken_settled(std::chrono::seconds(5)));
    CHECK(mount.count(":qD#") == 0);
    mount.set_position(6.0, 9.0);  // a real fall still stops it
    poll_until_sent(clock, mount, ":qD#");
    CHECK(mount.count(":qD#") == 1);
    poll_ticks(clock, 4);
    driver->abort_slew();
    driver->set_connected(false);
}

// A jog in the stopped direction from at or above the limit clears the mark, so the raising direction is never
// refused afterwards.
// Falsified by: ioptron_telescope_driver.cpp:4208 the mark set to 1 in place of 0: the raising direction is then
// refused below the limit.
TEST_CASE("iOptron telescope - a jog from above the limit clears the floor mark",
          "[ioptron][telescope][unit][fake][goto-safety][mutation]") {
    FakeIoptronMount mount("0036", 0.0);
    REQUIRE(mount.ok());
    mount.set_altitude_limit_reply("+10#");
    at_north_pole(mount, 15.0);
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    age_past_connect_grace(clock);
    MotionBoundThread cap;
    cap.attach(*driver);
    const double rate = driver->get_axis_rate_range(1).second;
    floor_stop(*driver, clock, mount, cap, 9.0);

    mount.set_position(6.0, 12.0);  // the tube was brought back above the limit
    poll_ticks(clock, 2);
    REQUIRE_NOTHROW(driver->move_axis(1, -rate));  // the lowering direction runs again: the mark is cleared
    driver->move_axis(1, 0.0);
    mount.set_position(6.0, 9.0);
    poll_ticks(clock, 2);
    CHECK_NOTHROW(driver->move_axis(1, rate));  // below the limit the raising direction is not refused
    driver->move_axis(1, 0.0);
    driver->abort_slew();
    driver->set_connected(false);
}

// Issue #2770: the floor's baseline belongs to one jog. The tube moved between two jogs (a GOTO, the handset), so the
// old jog's last altitude would read as a fall and stop the jog that brings the tube back up.
// Falsified by: ioptron_telescope_driver.cpp:1557 move_axis_under_lock() keeping jog_floor_ for a new jog (the raising
// jog is stopped at the altitude limit)
TEST_CASE("iOptron telescope - a new jog does not take the last jog's altitude as its baseline",
          "[ioptron][telescope][unit][fake][goto-safety][mutation]") {
    FakeIoptronMount mount("0036", 0.0);
    REQUIRE(mount.ok());
    mount.set_altitude_limit_reply("+10#");
    at_north_pole(mount, 15.0);
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    age_past_connect_grace(clock);
    MotionBoundThread cap;
    cap.attach(*driver);
    const double rate = driver->get_axis_rate_range(1).second;
    jog(*driver, clock, cap, 1, rate);
    poll_ticks(clock, 4);  // the floor has seen altitude 15
    driver->move_axis(1, 0.0);
    const int stops = mount.count(":qD#");
    mount.set_position(6.0, 6.0);  // the tube now stands below the limit
    poll_ticks(clock, 4);

    jog(*driver, clock, cap, 1, rate);
    poll_ticks(clock, 4);
    mount.set_position(6.0, 7.0);
    poll_ticks(clock, 4);
    REQUIRE(clock.wait_for_woken_settled(std::chrono::seconds(5)));
    CHECK(slewing_failure(*driver).empty());
    CHECK(mount.count(":qD#") == stops);
    CHECK(driver->get_slewing());
    driver->abort_slew();
    driver->set_connected(false);
}

// AbortSlew ends a MoveAxis, so the axis takes a PulseGuide again.
// Falsified by: ioptron_telescope_driver.cpp:3992 clear_jogs_locked() without motion_owner_.set_jogging(0, false), and
// :3993 without set_jogging(1, false) (the pulse is refused: "not allowed on an axis MoveAxis is moving")
TEST_CASE("iOptron telescope - an aborted MoveAxis does not refuse the next PulseGuide on its axis",
          "[ioptron][telescope][unit][fake][mutation]") {
    for (const int axis : {0, 1}) {
        CAPTURE(axis);
        FakeIoptronMount mount("0036", 0.0);
        REQUIRE(mount.ok());
        at_north_pole(mount, 45.0);
        FakeTaskClock clock;
        auto driver = hold_driver(mount, clock);
        age_past_connect_grace(clock);
        MotionBoundThread cap;
        cap.attach(*driver);
        const int direction = axis == 0 ? 2 : 0;  // guideEast, guideNorth
        jog(*driver, clock, cap, axis, driver->get_axis_rate_range(axis).second);
        require_alpaca_error([&] { driver->pulse_guide(direction, 50); }, AlpacaError::InvalidOperation);

        driver->abort_slew();
        poll_ticks(clock, 4);
        CHECK_NOTHROW(driver->pulse_guide(direction, 50));
        driver->set_connected(false);
    }
}

// Dec 35 at latitude +90 is exactly altitude 35.0 whatever the hour angle, so the restart sits on the 35 degree limit.
// Falsified by: ioptron_telescope_driver.cpp:4207 'altitude >= limit' as '>': a restart exactly at the limit is then
// refused.
TEST_CASE("iOptron telescope - a jog restarted exactly at the altitude limit is not refused",
          "[ioptron][telescope][unit][fake][goto-safety][mutation]") {
    FakeIoptronMount mount("0036", 0.0);
    REQUIRE(mount.ok());
    mount.set_altitude_limit_reply("+35#");
    at_north_pole(mount, 40.0);
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    age_past_connect_grace(clock);
    MotionBoundThread cap;
    cap.attach(*driver);
    const double rate = driver->get_axis_rate_range(1).second;
    floor_stop(*driver, clock, mount, cap, 34.0);
    mount.set_position(6.0, 35.0);
    poll_ticks(clock, 2);
    CHECK_NOTHROW(driver->move_axis(1, -rate));
    driver->move_axis(1, 0.0);
    driver->abort_slew();
    driver->set_connected(false);
}

// At the equator the jog's altitude is all hour angle: Dec 60 on the meridian is altitude 30, and 85 degrees west of
// it altitude 2.5, below the 10 degree limit, so the jog is stopped. The UTC is pinned so the sidereal time is 4 h.
// Falsified by: ioptron_telescope_driver.cpp:4234 the sidereal time as 0 or 42, :4235 the hour angle as 42 or with
// / 15, and :4238 cos(lat) as 0, cos(dec) as 0 or 42, cos(ha) as 0 or 42, or either product as a division: the
// altitude the floor computes then does not fall below the limit.
TEST_CASE("iOptron telescope - the jog floor takes the altitude from the hour angle at the frame's sidereal time",
          "[ioptron][telescope][unit][fake][goto-safety][mutation]") {
    FakeIoptronMount mount("0036", 0.0);
    REQUIRE(mount.ok());
    mount.set_altitude_limit_reply("+10#");
    mount.set_gps(0, 0.0, 0.0);
    mount.set_position(4.0, 60.0);
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    driver->set_utc_date(std::chrono::system_clock::from_time_t(1700007877));  // sidereal time 4 h at Greenwich
    age_past_connect_grace(clock);
    MotionBoundThread cap;
    cap.attach(*driver);
    const double lst = driver->get_sidereal_time();
    REQUIRE(lst > 3.0);
    REQUIRE(lst < 5.0);
    jog(*driver, clock, cap, 1, -driver->get_axis_rate_range(1).second);
    mount.set_position(alpacacore::util::wrap_hours(lst), 60.0);  // on the meridian: altitude 30
    poll_ticks(clock, 3);
    REQUIRE(mount.count(":qD#") == 0);
    mount.set_position(alpacacore::util::wrap_hours(lst - 85.0 / 15.0), 60.0);  // altitude 2.5
    poll_until_sent(clock, mount, ":qD#");
    CHECK(mount.count(":qD#") == 1);
    poll_ticks(clock, 4);
    CHECK(contains(slewing_failure(*driver), "MoveAxis stopped at the mount's altitude limit 10"));
    driver->abort_slew();
    driver->set_connected(false);
}

// ── The clock-sync body (run_clock_sync, retry_mount_command) ─────────────────────────────────────────────────────

namespace {

// RC51 on 2026-11-19 (see test_ioptron_clock_sync_slot.cpp): the host's stale boot time and its stepped time.
const auto kStaleHost = std::chrono::system_clock::time_point(std::chrono::seconds(1795079157));
const auto kRealHost = std::chrono::system_clock::time_point(std::chrono::seconds(1795103664));
const auto kMountPowerUp = std::chrono::system_clock::time_point(std::chrono::seconds(1483272042));
constexpr std::chrono::milliseconds kRc51Step{24507000};
const alpacacore::util::HostClockEvent kStepped{alpacacore::util::HostClockEvent::Kind::Stepped, kRc51Step};

constexpr double kSiteLat = -33.856784;
constexpr double kSiteLon = 151.215297;

std::string gut_reply_for(std::chrono::system_clock::time_point utc) {
    const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                        utc - std::chrono::system_clock::time_point(std::chrono::seconds(946728000)))
                        .count();
    char text[32];
    std::snprintf(text, sizeof text, "+0000%013lld#", static_cast<long long>(ms));
    return text;
}

std::chrono::system_clock::time_point sut_time(const std::string& command) {
    return std::chrono::system_clock::time_point(std::chrono::seconds(946728000)) +
           std::chrono::milliseconds(std::stoll(command.substr(4, 13)));
}

// The degrees an ":SLA" or ":SLO" command carries.
double site_value(const std::string& command) { return std::stoll(command.substr(4, 9)) / 360000.0; }

// A mount connected with a configured site and clock sync on (the case sets the host clock trust first); the mount's
// own stored site is (10, 20) so a value the driver did not publish reads differently. `passes` counts the clock-sync
// body's finished passes. The poll is paused, the motion bound watchdog refused and the MoveAxis caps never run.
struct SyncRig {
    alpacacore::test::CaseWatchdog watchdog{std::chrono::seconds(90)};
    FakeIoptronMount mount{"0036", 0.0};
    FakeTaskClock clock;
    std::atomic<long long> host_s{
        std::chrono::duration_cast<std::chrono::seconds>(kStaleHost.time_since_epoch()).count()};
    std::atomic<int> passes{0};
    std::unique_ptr<alpacacore::TelescopeDriver> driver;

    explicit SyncRig(double lat = kSiteLat, double lon = kSiteLon) {
        REQUIRE(mount.ok());
        mount.set_utc_reply(gut_reply_for(kMountPowerUp));
        mount.set_gps(0, 10.0, 20.0);
        driver = io::create_ioptron_telescope_with_site(0, endpoint(mount.port()), lat, lon, std::nullopt, true, clock);
        io::set_state_poll_paused_for_testing(*driver, true);
        io::set_host_utc_source_for_testing(
            *driver, [this] { return std::chrono::system_clock::time_point(std::chrono::seconds(host_s.load())); });
        io::seams_for_testing(*driver).clock_sync_utc.set([this](bool after_send) {
            if (after_send) ++passes;
        });
    }
    ~SyncRig() {
        if (driver) driver->set_connected(false);
    }
    // Connects and lets the body past its start delay.
    void start() {
        driver->set_connected(true);
        REQUIRE(clock.wait_for_waiters(2, std::chrono::seconds(5)));
        clock.advance(250ms);
    }
    // Connects and waits for the connect pass to finish.
    void connect() {
        start();
        REQUIRE(wait_until([&] { return passes.load() == 1; }));
        REQUIRE(wait_until([&] { return !io::clock_sync_running_for_testing(*driver); }));
        io::seams_for_testing(*driver).motion_bound_watchdog_spawn.set([](std::function<void()>) -> std::thread {
            throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
        });
        io::seams_for_testing(*driver).move_axis_cap_spawn.set(
            [this](std::function<void()>) { return clock.spawn_without_body(); });
    }
    void set_host(std::chrono::system_clock::time_point utc) {
        host_s.store(std::chrono::duration_cast<std::chrono::seconds>(utc.time_since_epoch()).count());
    }
    void host_clock_changed() {
        driver->on_host_clock_changed(kStepped);
        REQUIRE(clock.wait_for_waiters(2, std::chrono::seconds(5)));
        clock.advance(250ms);
    }
};

struct RestoreTimezone {
    std::optional<std::string> previous;
    RestoreTimezone() {
        if (const auto* tz = std::getenv("TZ")) previous = tz;
    }
    ~RestoreTimezone() {
        if (previous) {
            ::setenv("TZ", previous->c_str(), 1);
        } else {
            ::unsetenv("TZ");
        }
        ::tzset();
    }
    RestoreTimezone(const RestoreTimezone&) = delete;
    RestoreTimezone& operator=(const RestoreTimezone&) = delete;
};

}  // namespace

// The connect's pass sends the configured site: its latitude, its hemisphere and its longitude, and publishes them.
// Falsified by: ioptron_telescope_driver.cpp:4524 and :4538 latitude or longitude sent as 42, :4535 the hemisphere
// write dropped or its test as '<', :4544 the longitude's write generation as 42 and :4611 lon.has_value() as false
// (the configured longitude is then not published and the getter reads the mount's own).
TEST_CASE("iOptron telescope - the connect's clock sync sends and publishes the configured site",
          "[ioptron][telescope][unit][fake][taskclock][mutation]") {
    alpacacore::test::HostClockTrustGuard untrusted(false);
    SyncRig rig;
    rig.connect();
    REQUIRE(rig.mount.count(":SLA") == 1);
    REQUIRE(rig.mount.count(":SLO") == 1);
    CHECK(site_value(last_with_prefix(rig.mount, ":SLA")) == Catch::Approx(kSiteLat).margin(1e-5));
    CHECK(site_value(last_with_prefix(rig.mount, ":SLO")) == Catch::Approx(kSiteLon).margin(1e-5));
    CHECK(rig.mount.count(":SHE0#") == 1);  // southern
    CHECK(rig.mount.count(":SHE1#") == 0);
    CHECK(rig.driver->get_site_latitude() == Catch::Approx(kSiteLat).margin(1e-6));
    CHECK(rig.driver->get_site_longitude() == Catch::Approx(kSiteLon).margin(1e-6));
}

// Falsified by: ioptron_telescope_driver.cpp:4535 'latitude >= 0.0' as '>': the equator is then sent as southern.
TEST_CASE("iOptron telescope - the connect's clock sync sends latitude 0 as the northern hemisphere",
          "[ioptron][telescope][unit][fake][taskclock][mutation]") {
    alpacacore::test::HostClockTrustGuard untrusted(false);
    SyncRig rig(0.0, 0.0);
    rig.connect();
    CHECK(rig.mount.count(":SHE1#") == 1);
    CHECK(rig.mount.count(":SHE0#") == 0);
}

// A site command that fails every attempt is sent three times, 750 ms apart, and the body goes on at once after the
// third. The coordinate it carries is the mount's own, read again after the failure (the write can have arrived with
// only its reply lost), never the configured value; the other coordinate is published as configured.
// Falsified by: ioptron_telescope_driver.cpp retry_mount_command() the attempt starting at 0, '<=' as '<' or counting
// down, or a wait after the last attempt; run_clock_sync() lat_taken or lon_taken as has_value() (the configured value
// is then served), or the site read after a failed write dropped (the getter then reads the connect's 10 or 20).
TEST_CASE("iOptron telescope - a site command that fails three times is given up and the body goes on",
          "[ioptron][telescope][unit][fake][taskclock][mutation]") {
    alpacacore::test::HostClockTrustGuard untrusted(false);
    std::string command;
    std::string label;
    SECTION("the latitude") {
        command = ":SLA";
        label = "site latitude";
    }
    SECTION("the hemisphere") {
        command = ":SHE";
        label = "hemisphere";
    }
    SECTION("the longitude") {
        command = ":SLO";
        label = "site longitude";
    }
    IoptronLog log;
    SyncRig rig;
    FaultGuard fault(EHOSTUNREACH, [command](const std::string& sent) { return sent.starts_with(command); });
    fault.arm();
    rig.start();
    for (int attempt = 1; attempt <= 3; ++attempt) {
        CAPTURE(attempt);
        REQUIRE(wait_until([&] { return fault.failed() == attempt; }, std::chrono::seconds(5)));
        if (attempt < 3) {
            REQUIRE(rig.clock.wait_for_waiters(2, std::chrono::seconds(5)));  // the 750 ms retry wait
            if (attempt == 2) rig.mount.set_gps(0, 11.0, 21.0);  // the mount's site is no longer the connect's
            rig.clock.advance(750ms);
        }
    }
    // No wait after the third: the pass finishes without the clock moving on. The pass is counted before the body
    // publishes the site, so wait for the body itself.
    CHECK(wait_until([&] { return rig.passes.load() == 1; }, std::chrono::seconds(3)));
    REQUIRE(wait_until([&] { return !io::clock_sync_running_for_testing(*rig.driver); }));
    fault.disarm();
    CHECK(fault.failed() == 3);
    CHECK(rig.mount.count(":SHE0#") == (command == ":SHE" ? 0 : 1));
    CHECK(log.contains("Failed to sync " + label));
    const bool latitude_failed = command != ":SLO";
    CHECK(rig.driver->get_site_latitude() == Catch::Approx(latitude_failed ? 11.0 : kSiteLat).margin(1e-6));
    CHECK(rig.driver->get_site_longitude() == Catch::Approx(latitude_failed ? kSiteLon : 21.0).margin(1e-6));
}

// The site read after a failed site write fails too: the coordinate is unknown, since the write can have reached the
// mount. Its getter raises while the mount does not answer, and the first read after that is the mount's own.
// Falsified by: ioptron_telescope_driver.cpp run_clock_sync() the catch around the site read after a failed write
// leaving the site known (the getter then serves the connect's 10 or 20 for 60 s), or lat_taken or lon_taken as
// has_value() (it then serves the configured value).
TEST_CASE("iOptron telescope - a failed site write with no site read after it leaves the site unknown",
          "[ioptron][telescope][unit][fake][taskclock][mutation]") {
    alpacacore::test::HostClockTrustGuard untrusted(false);
    std::string command;
    SECTION("the latitude") { command = ":SLA"; }
    SECTION("the longitude") { command = ":SLO"; }
    const bool latitude_failed = command == ":SLA";
    IoptronLog log;
    SyncRig rig;
    FaultGuard fault(EHOSTUNREACH, [command](const std::string& sent) {
        return sent.starts_with(command) || sent.starts_with(":GLS");
    });
    rig.driver->set_connected(true);
    REQUIRE(rig.clock.wait_for_waiters(2, std::chrono::seconds(5)));  // the body in its start delay
    fault.arm();                                                      // after the connect's own :GLS#
    rig.clock.advance(250ms);
    for (int attempt = 1; attempt < 3; ++attempt) {
        CAPTURE(attempt);
        REQUIRE(wait_until([&] { return fault.failed() == attempt; }));
        REQUIRE(rig.clock.wait_for_waiters(2, std::chrono::seconds(5)));  // the 750 ms retry wait
        rig.clock.advance(750ms);
    }
    REQUIRE(wait_until([&] { return rig.passes.load() == 1; }));
    REQUIRE(wait_until([&] { return !io::clock_sync_running_for_testing(*rig.driver); }));
    CHECK(fault.failed() == 4);  // three site writes, one :GLS#
    CHECK(log.contains("Failed to read the site after a failed site write"));

    const auto failed_coordinate = [&] {
        return latitude_failed ? rig.driver->get_site_latitude() : rig.driver->get_site_longitude();
    };
    alpacacore::test::require_alpaca_error([&] { (void)failed_coordinate(); },
                                           alpacacore::AlpacaError::DriverException);
    alpacacore::test::require_alpaca_error([&] { (void)rig.driver->get_side_of_pier(); },
                                           alpacacore::AlpacaError::InvalidOperation);

    // The mount answers again, with no time passed.
    rig.mount.set_gps(0, 11.0, 21.0);
    fault.disarm();
    CHECK(failed_coordinate() == Catch::Approx(latitude_failed ? 11.0 : 21.0).margin(1e-6));
    CHECK(rig.driver->get_site_latitude() == Catch::Approx(11.0).margin(1e-6));
    CHECK(rig.driver->get_site_longitude() == Catch::Approx(21.0).margin(1e-6));
}

// The host is in a zone 10 h east of UTC with daylight saving from October to April; in July the mount is sent +600
// minutes and no DST.
// Falsified by: ioptron_telescope_driver.cpp:4272 the offset taken as seconds * 60 (clamped to +780), :4279 the DST
// flag as '<=', '>=' or true, and :4555 the zone taken at the time 0 or 42 (January 1970, DST on, +660).
TEST_CASE("iOptron telescope - the clock sync sends the host's timezone and DST at the host's time",
          "[ioptron][telescope][unit][fake][taskclock][timezone-limit][mutation]") {
    RestoreTimezone restore;
    REQUIRE(::setenv("TZ", "AEST-10AEDT,M10.1.0,M4.1.0/3", 1) == 0);
    ::tzset();
    alpacacore::test::HostClockTrustGuard trusted(true);
    SyncRig rig;
    rig.set_host(std::chrono::system_clock::from_time_t(1784073600));  // 2026-07-15
    rig.connect();
    CHECK(rig.mount.count(":SG+600#") == 1);
    CHECK(rig.mount.count(":SDS0#") == 1);
    CHECK(rig.mount.count(":SDS1#") == 0);
}

// ── The host clock re-sync (start_resync_transition_locked, run_clock_sync) ────────────────────────────────────────

// A host clock change that arrives while a disconnect holds the transition lock is drained as it lets go, and starts
// nothing on the now disconnected driver.
// Falsified by: ioptron_telescope_driver.cpp:4342 the published_connected_ check dropped: a re-sync body then starts
// after the disconnect.
TEST_CASE("iOptron telescope - a host clock change during a disconnect starts no re-sync",
          "[ioptron][telescope][unit][fake][taskclock][utcdate][mutation]") {
    alpacacore::test::HostClockTrustGuard untrusted(false);
    SyncRig rig;
    rig.connect();
    alpacacore::test::Latch held;
    io::seams_for_testing(*rig.driver).connected_entry.set([&] { held.block(); });
    std::thread client([&] { rig.driver->set_connected(false); });
    REQUIRE(held.wait_entered());
    rig.set_host(kRealHost);
    alpacacore::util::HostClockTrust::mark_set("test step");
    rig.driver->on_host_clock_changed(kStepped);  // the lock is held: the change is left pending
    held.release();
    client.join();
    io::seams_for_testing(*rig.driver).connected_entry.set({});
    REQUIRE_FALSE(rig.driver->get_connected());
    CHECK_FALSE(rig.clock.wait_for_waiters(1, 300ms));
    CHECK_FALSE(io::clock_sync_running_for_testing(*rig.driver));
    CHECK(rig.mount.count(":SUT") == 0);
}

// A client's UTCDate write from before the host clock change is older than the re-sync: the re-sync still writes the
// host time and takes it as the anchor.
// Falsified by: ioptron_telescope_driver.cpp:4343 the decided generation passed as 0 (the earlier write then counts
// as newer and the :SUT is skipped) and :4585 synced_generation as 0 (the anchor is then not published).
TEST_CASE("iOptron telescope - a re-sync after an earlier client UTCDate write writes the host time",
          "[ioptron][telescope][unit][fake][taskclock][utcdate][mutation]") {
    alpacacore::test::HostClockTrustGuard untrusted(false);
    SyncRig rig;
    rig.connect();
    const auto client_utc = kRealHost + std::chrono::hours(1);
    rig.driver->set_utc_date(client_utc);
    REQUIRE(rig.mount.count(":SUT") == 1);
    rig.set_host(kRealHost);
    alpacacore::util::HostClockTrust::mark_set("test step");
    rig.host_clock_changed();
    REQUIRE(wait_until([&] { return rig.passes.load() == 2; }));
    REQUIRE(wait_until([&] { return !io::clock_sync_running_for_testing(*rig.driver); }));
    CHECK(rig.mount.count(":SUT") == 2);
    CHECK(sut_time(last_with_prefix(rig.mount, ":SUT")) == kRealHost);
    const auto utc = rig.driver->get_utc_date();
    CHECK(utc >= kRealHost);
    CHECK(utc - kRealHost < std::chrono::seconds(2));
}

// A re-sync whose :SUT a newer client UTCDate write replaced reads the mount clock once (before), not again after.
// Falsified by: ioptron_telescope_driver.cpp:4591 synced_time.valid() as true: the "mount UTC a -> b" read then goes
// out with no :SUT sent.
TEST_CASE("iOptron telescope - a re-sync that sends no :SUT does not read the mount clock again",
          "[ioptron][telescope][unit][fake][taskclock][utcdate][mutation]") {
    alpacacore::test::HostClockTrustGuard untrusted(false);
    IoptronLog log;
    SyncRig rig;
    rig.connect();
    std::atomic<bool> wrote{false};
    io::seams_for_testing(*rig.driver).clock_sync_before_utc_exchange.set([&] {
        if (!wrote.exchange(true)) rig.driver->set_utc_date(kRealHost + std::chrono::hours(1));
    });
    rig.set_host(kRealHost);
    alpacacore::util::HostClockTrust::mark_set("test step");
    const auto before = rig.mount.commands().size();
    rig.host_clock_changed();
    REQUIRE(wait_until([&] { return rig.passes.load() == 2; }));
    REQUIRE(wait_until([&] { return !io::clock_sync_running_for_testing(*rig.driver); }));
    CHECK(wrote.load());
    CHECK(log.contains("a client wrote UTCDate since"));
    CHECK(count_since(rig.mount, before, ":GUT#") == 1);
    CHECK(count_since(rig.mount, before, ":SUT") == 1);  // the client's
}

// A host clock re-sync that a newer one supersedes just before its clock write leaves that write to the newer one.
// Falsified by: ioptron_telescope_driver.cpp run_clock_sync drop "|| ctx.stop_reason() != util::StopReason::None" from
// the `gated_write` lambda (the superseded body still sends its :SUT).
TEST_CASE("iOptron telescope - a re-sync superseded just before its clock write sends no :SUT",
          "[ioptron][telescope][unit][fake][taskclock][utcdate][mutation]") {
    alpacacore::test::HostClockTrustGuard untrusted(false);
    alpacacore::test::MotionWorker first;
    SyncRig rig;
    rig.connect();
    io::seams_for_testing(*rig.driver).clock_sync_spawn.set([&, held = false](std::function<void()> body) mutable {
        return std::exchange(held, true) ? std::thread(std::move(body)) : first.spawn()(std::move(body));
    });
    std::atomic<bool> superseded{false};
    io::seams_for_testing(*rig.driver).clock_sync_before_utc_exchange.set([&] {
        if (superseded.exchange(true)) return;
        std::async(std::launch::async, [&] { rig.driver->on_host_clock_changed(kStepped); }).get();
    });
    rig.set_host(kRealHost);
    alpacacore::util::HostClockTrust::mark_set("test step");
    rig.host_clock_changed();
    // The newer body still waits out its start delay on the task clock, so any :SUT here is the older one's.
    REQUIRE(wait_until([&] { return first.state->exited.load(); }));
    REQUIRE(superseded.load());
    CHECK(rig.mount.count(":SUT") == 0);
}

// A re-sync on a host clock that is still not trusted stops silently: nothing is written and the pass is not counted.
// Falsified by: ioptron_telescope_driver.cpp:4454 HostClockTrust::trusted() as true for a re-sync.
TEST_CASE("iOptron telescope - a re-sync on an untrusted host clock writes nothing",
          "[ioptron][telescope][unit][fake][taskclock][utcdate][mutation]") {
    alpacacore::test::HostClockTrustGuard untrusted(false);
    SyncRig rig;
    rig.connect();
    const auto sla = rig.mount.count(":SLA");
    rig.set_host(kRealHost);
    rig.host_clock_changed();
    REQUIRE(wait_until([&] { return !io::clock_sync_running_for_testing(*rig.driver); }));
    CHECK(rig.passes.load() == 1);
    CHECK(rig.mount.count(":SUT") == 0);
    CHECK(rig.mount.count(":SLA") == sla);
}

// A MoveAxis that starts after the re-sync's first motion wait and is held past the 15 min bound ends the re-sync in
// its first write's wait: no later write waits again and the pass is not counted.
// Falsified by: ioptron_telescope_driver.cpp:4405 gave_up not set (= 0): the body then goes on and counts the pass.
TEST_CASE("iOptron telescope - a re-sync that gives up inside a write ends with no pass",
          "[ioptron][telescope][unit][fake][taskclock][utcdate][mutation]") {
    alpacacore::test::HostClockTrustGuard untrusted(false);
    IoptronLog log;
    SyncRig rig;
    rig.connect();
    std::atomic<bool> moved{false};
    io::seams_for_testing(*rig.driver).clock_sync_resync.set([&] {
        if (!moved.exchange(true)) rig.driver->move_axis(0, rig.driver->get_axis_rate_range(0).first);
    });
    rig.set_host(kRealHost);
    alpacacore::util::HostClockTrust::mark_set("test step");
    rig.host_clock_changed();
    REQUIRE(wait_until([&] { return log.contains("waits for the motion to end"); }));
    REQUIRE(moved.load());
    REQUIRE(rig.clock.wait_for_waiters(2, std::chrono::seconds(5)));
    rig.clock.advance(alpacacore::util::kHostClockResyncMotionBound - alpacacore::util::kHostClockResyncMotionPoll);
    REQUIRE(rig.clock.wait_for_woken_settled(std::chrono::seconds(5)));
    REQUIRE(rig.clock.wait_for_waiters(2, std::chrono::seconds(5)));
    rig.clock.advance(alpacacore::util::kHostClockResyncMotionPoll);
    REQUIRE(rig.clock.wait_for_woken_settled(std::chrono::seconds(5)));
    REQUIRE(wait_until([&] { return !io::clock_sync_running_for_testing(*rig.driver); }, std::chrono::seconds(5)));
    CHECK(log.count("re-sync gives up") == 1);
    CHECK(rig.passes.load() == 1);
    CHECK(rig.mount.count(":SUT") == 0);
    rig.driver->move_axis(0, 0.0);
}

// A host clock re-sync that a newer one supersedes after its motion wait reads nothing more from the mount.
// Falsified by: ioptron_telescope_driver.cpp run_clock_sync drop "|| ctx.stop_reason() != util::StopReason::None" from
// the `exchange` lambda (the superseded body still sends its :GUT#).
TEST_CASE("iOptron telescope - a re-sync superseded after its motion wait does not read the mount clock",
          "[ioptron][telescope][unit][fake][taskclock][utcdate][mutation]") {
    alpacacore::test::HostClockTrustGuard untrusted(false);
    alpacacore::test::MotionWorker first;
    SyncRig rig;
    rig.connect();
    io::seams_for_testing(*rig.driver).clock_sync_spawn.set([&, held = false](std::function<void()> body) mutable {
        return std::exchange(held, true) ? std::thread(std::move(body)) : first.spawn()(std::move(body));
    });
    std::atomic<bool> superseded{false};
    io::seams_for_testing(*rig.driver).clock_sync_resync.set([&] {
        if (superseded.exchange(true)) return;
        std::async(std::launch::async, [&] { rig.driver->on_host_clock_changed(kStepped); }).get();
    });
    rig.set_host(kRealHost);
    alpacacore::util::HostClockTrust::mark_set("test step");
    const int clock_reads = rig.mount.count(":GUT#");
    rig.host_clock_changed();
    // The newer body still waits out its start delay on the task clock, so any read here is the older one's.
    REQUIRE(wait_until([&] { return first.state->exited.load(); }));
    REQUIRE(superseded.load());
    CHECK(rig.mount.count(":GUT#") == clock_reads);
    CHECK(rig.mount.count(":SUT") == 0);
}

// A re-sync that gives up in its first motion wait ends there: it does not read the mount clock.
// Falsified by: ioptron_telescope_driver.cpp:4506 the first motion wait taken as done: the body then calls the
// re-sync hook and reads :GUT# after giving up.
TEST_CASE("iOptron telescope - a re-sync that gives up in its first motion wait reads nothing more",
          "[ioptron][telescope][unit][fake][taskclock][utcdate][mutation]") {
    alpacacore::test::HostClockTrustGuard untrusted(false);
    IoptronLog log;
    SyncRig rig;
    rig.connect();
    std::atomic<int> hooks{0};
    io::seams_for_testing(*rig.driver).clock_sync_resync.set([&] { ++hooks; });
    rig.driver->move_axis(0, rig.driver->get_axis_rate_range(0).first);
    rig.set_host(kRealHost);
    alpacacore::util::HostClockTrust::mark_set("test step");
    const auto before = rig.mount.commands().size();
    rig.host_clock_changed();
    REQUIRE(wait_until([&] { return log.contains("waits for the motion to end"); }));
    REQUIRE(rig.clock.wait_for_waiters(2, std::chrono::seconds(5)));
    rig.clock.advance(alpacacore::util::kHostClockResyncMotionBound - alpacacore::util::kHostClockResyncMotionPoll);
    REQUIRE(rig.clock.wait_for_woken_settled(std::chrono::seconds(5)));
    REQUIRE(rig.clock.wait_for_waiters(2, std::chrono::seconds(5)));
    rig.clock.advance(alpacacore::util::kHostClockResyncMotionPoll);
    REQUIRE(rig.clock.wait_for_woken_settled(std::chrono::seconds(5)));
    REQUIRE(wait_until([&] { return !io::clock_sync_running_for_testing(*rig.driver); }, std::chrono::seconds(5)));
    CHECK(log.contains("re-sync gives up"));
    CHECK(hooks.load() == 0);
    CHECK(count_since(rig.mount, before, ":GUT#") == 0);
    rig.driver->move_axis(0, 0.0);
}

// Dec 35 at latitude +90 is exactly altitude 35.0: a jog that falls onto the 35 degree limit has not crossed it.
// Falsified by: ioptron_telescope_driver.cpp:3915 'altitude < limit' as '<=': the jog is then stopped at the limit.
TEST_CASE("iOptron telescope - a jog that falls exactly onto the altitude limit runs on",
          "[ioptron][telescope][unit][fake][goto-safety][mutation]") {
    FakeIoptronMount mount("0036", 0.0);
    REQUIRE(mount.ok());
    mount.set_altitude_limit_reply("+35#");
    at_north_pole(mount, 40.0);
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    age_past_connect_grace(clock);
    MotionBoundThread cap;
    cap.attach(*driver);
    jog(*driver, clock, cap, 1, -driver->get_axis_rate_range(1).second);
    mount.set_position(6.0, 36.0);
    poll_ticks(clock, 3);
    mount.set_position(6.0, 35.0);
    poll_ticks(clock, 3);
    REQUIRE(clock.wait_for_woken_settled(std::chrono::seconds(5)));
    CHECK(mount.count(":qD#") == 0);
    mount.set_position(6.0, 34.0);  // below it the floor stops the jog
    poll_until_sent(clock, mount, ":qD#");
    CHECK(mount.count(":qD#") == 1);
    poll_ticks(clock, 4);
    driver->abort_slew();
    driver->set_connected(false);
}

// After a verified GOTO bound stop the restored Tracking rewrites the held frame as stopped, so a command served from
// that frame before the next poll does not see the GOTO's "slewing". The GOTO starts 100 ms off the poll's 250 ms grid,
// so the stop check (and its restore) wakes between two polls.
// Falsified by: ioptron_telescope_driver.cpp:3848 the frame left at is_slewing = 1: a site write is then refused as
// "while the mount is moving".
TEST_CASE("iOptron telescope - after a verified GOTO bound stop the held frame reads stopped",
          "[ioptron][telescope][unit][fake][goto-safety][mutation]") {
    FakeIoptronMount mount("0012", 0.0);
    REQUIRE(mount.ok());
    mount.set_system_status(1);
    mount.set_goto_tracks_off(true);
    FakeTaskClock clock;
    auto driver = hold_driver(mount, clock);
    alpacacore::test::MotionWorker check;
    io::seams_for_testing(*driver).stop_verify_spawn.set(check.spawn());
    age_past_connect_grace(clock);
    MotionBoundThread watchdog;
    watchdog.attach(*driver);
    driver->set_tracking(true);
    clock.advance(100ms);
    REQUIRE(clock.wait_for_woken_settled(std::chrono::seconds(5)));
    driver->slew_to_coordinates_async(12.0, 20.0);
    REQUIRE(wait_for_goto_dispatch(mount, 0));
    REQUIRE(clock.wait_for_waiter_thread(watchdog.current(), std::chrono::seconds(5)));
    const int restores = mount.count(":ST1#");
    advance_polling(clock, std::chrono::seconds(76));
    // Keep the 50 ms grid so the restore still lands between state polls.
    bool checking = false;
    for (int i = 0; i < 400 && mount.count(":ST1#") == restores; ++i) {
        clock.advance(50ms);
        REQUIRE(clock.wait_for_woken_settled(5s));
        if (!checking && mount.count(":Q#") > 0) {
            REQUIRE(check.parked(clock));
            checking = true;
        }
    }
    REQUIRE(mount.count(":ST1#") > restores);
    REQUIRE(mount.count(":Q#") == 1);
    REQUIRE(contains(slewing_failure(*driver), "did not end within 77 s"));
    CHECK_NOTHROW(driver->set_site_longitude(-70.0));
    driver->abort_slew();
    driver->set_connected(false);
}
