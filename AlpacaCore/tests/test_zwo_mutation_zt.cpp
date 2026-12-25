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

// ZWO AM telescope driver cases for the Mull survivors of #3274: each pins one date conversion, connect step, guard,
// reset or test seam of zwo_telescope_driver.cpp that no other case told apart from its mutant. The mount is
// FakeZwoMount on a FakeTaskClock (decision 0005): driver timers move only with the fake clock.

#include <alpacacore/telescope_driver.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/host_clock_trust.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/util/motion_guards.h>
#include <alpacacore/vendor/zwo/zwo_mount_protocol_wrapper.h>
#include <alpacacore/vendor/zwo/zwo_telescope_driver.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <functional>
#include <future>
#include <list>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>
#include <system_error>
#include <thread>
#include <utility>
#include <vector>

#include "catch2_compat.h"
#include "driver_rig.h"
#include "fake_task_clock.h"
#include "fake_usb_serial_tree.h"
#include "fake_zwo_mount.h"

namespace {

namespace AlpacaError = alpacacore::AlpacaError;
namespace zwo = alpacacore::vendor::zwo;
using alpacacore::AlpacaException;
using alpacacore::TelescopeDriver;
using alpacacore::test::error_code_of;
using alpacacore::test::FakeMountMotionModel;
using alpacacore::test::FakeTaskClock;
using alpacacore::test::FakeZwoMount;
using alpacacore::test::wait_until;
using namespace std::chrono_literals;

constexpr double kHalfSidereal = 0.5 * 360.0 / 86164.0905;
constexpr auto kReal = 5s;  // real-time bound on a rendezvous, never a driver timer

// The site FakeZwoMount answers to ":GMGE#": -33*51:24 and a west-positive -151*12:55.
constexpr double kMountLatitude = -(33.0 + 51.0 / 60.0 + 24.0 / 3600.0);

struct Options {
    std::optional<double> latitude = 30.0;
    std::optional<double> longitude = -100.0;
    std::optional<bool> sync_time = false;
    int response_timeout_ms = 2000;
};

struct Rig {
    FakeTaskClock clock;
    FakeZwoMount mount{clock};
    alpacacore::test::CountedBodies gotos;  // GOTO setup bodies
    std::unique_ptr<TelescopeDriver> driver;
    std::list<std::future<void>> calls;  // callers started with call(); finished before the driver is destroyed

    explicit Rig(Options options = {}) {
        mount.override_reply(":Gps", "e1");  // AM5N: optional query unsupported
        mount.set_slew_duration(0ns);
        zwo::ConnectionInfo info;
        info.type = zwo::ConnectionType::Network;
        info.host = "127.0.0.1";
        info.tcp_port = mount.port();
        info.response_timeout_ms = options.response_timeout_ms;
        driver = zwo::create_zwo_telescope_with_site(0, info, options.latitude, options.longitude, {},
                                                     options.sync_time, clock);
        zwo::seams_for_testing(*driver).goto_spawn.set(gotos.factory());
    }
    ~Rig() {
        mount.release();
        for (auto& call : calls) {
            if (!call.valid()) continue;
            if (!clock.drain_until([&] { return call.wait_for(10ms) == std::future_status::ready; }, 1min, 10s)) {
                FAIL_CHECK("a client call did not return before driver teardown");
                std::abort();
            }
        }
    }
    std::future<void>& call(std::function<void()> fn) {
        calls.push_back(alpacacore::test::async_running(std::move(fn)));
        return calls.back();
    }
    void connect() {
        REQUIRE(mount.ok());
        driver->set_connected(true);
        REQUIRE(driver->get_connected());
        REQUIRE(clock.wait_for_waiters(1, kReal));  // the poll loop
    }
    // One poll period: the poll is parked, the clock moves, every woken waiter finishes its step.
    void tick(std::chrono::nanoseconds duration = 250ms) {
        REQUIRE(clock.wait_for_waiters(1, kReal));
        clock.advance(duration);
        REQUIRE(clock.wait_for_woken_settled(kReal));
    }
    // Steps the clock until the driver has noted the lost link. Not tick(): the poll loop ends itself at the loss, so
    // one that ends after a read of Connected leaves no waiter to wait for.
    void await_link_lost() { REQUIRE(alpacacore::test::step_until_disconnected(clock, *driver)); }
    // The poll or a previous cap can satisfy tick(). Wait for this jog's own worker before advancing (#3703).
    void start_capped_jog(int axis) {
        const auto parked = clock.waiter_threads();
        driver->move_axis(axis, 1.0);
        REQUIRE(clock.wait_for_waiter_other_than(parked, kReal));
    }
    // Both a verified and a failed cap stop publish a DriverException through Slewing. Allow up to ten fake
    // seconds for that result, well before a second jog started at 40 s could reach its own limit.
    void await_cap_result(std::string_view expected) {
        std::string message;
        int code = 0;
        for (int i = 0; i < 40 && code == 0; ++i) {
            tick();
            code = error_code_of([&] { (void)driver->get_slewing(); }, &message);
        }
        REQUIRE(code == AlpacaError::DriverException);
        REQUIRE(message.find(expected) != std::string::npos);
    }
    // Three failed status polls latch the communications fault (Connected stays true).
    void latch_fault() {
        const int positions = mount.count(":GR");
        mount.override_reply(":GU", "e1");
        tick();
        tick();
        tick();
        REQUIRE(driver->get_connected());
        REQUIRE_FALSE(driver->get_link_fault().empty());
        CHECK(mount.count(":GR") == positions);  // a failed status skips the position pair
    }
    auto stops() const {
        const auto all = mount.commands();
        return std::count(all.begin(), all.end(), ":Q");
    }
    // The last command that starts with @p prefix.
    std::string last(const std::string& prefix) const {
        const auto all = mount.commands();
        for (auto it = all.rbegin(); it != all.rend(); ++it) {
            if (it->rfind(prefix, 0) == 0) return *it;
        }
        return {};
    }
};

std::chrono::system_clock::time_point utc(int y, unsigned m, unsigned d, int hh, int mm, int ss) {
    return std::chrono::sys_days{std::chrono::year{y} / std::chrono::month{m} / std::chrono::day{d}} +
           std::chrono::hours(hh) + std::chrono::minutes(mm) + std::chrono::seconds(ss);
}

}  // namespace

// ---- Dates ------------------------------------------------------------------------------------------------------

TEST_CASE("ZWO telescope - a UTCDate write sends the civil date of a leap day, a February and a date before 2000",
          "[zwo][telescope][unit][mutation]") {
    Rig rig;
    rig.connect();
    rig.driver->set_utc_date(utc(1990, 6, 15, 12, 34, 56));
    CHECK(rig.last(":SMTI") == ":SMTI06/15/90&12:34:56&+00:00");
    rig.driver->set_utc_date(utc(1990, 3, 2, 0, 0, 0));
    CHECK(rig.last(":SMTI") == ":SMTI03/02/90&00:00:00&+00:00");
    rig.driver->set_utc_date(utc(2000, 2, 29, 0, 0, 0));
    CHECK(rig.last(":SMTI") == ":SMTI02/29/00&00:00:00&+00:00");
    rig.driver->set_utc_date(utc(2026, 2, 15, 1, 2, 3));
    CHECK(rig.last(":SMTI") == ":SMTI02/15/26&01:02:03&+00:00");
    rig.driver->set_utc_date(utc(2026, 12, 13, 23, 59, 59));
    CHECK(rig.last(":SMTI") == ":SMTI12/13/26&23:59:59&+00:00");
}

TEST_CASE("ZWO telescope - the mount clock read at connect is taken at the first and last second of a day",
          "[zwo][telescope][unit][mutation]") {
    Rig rig;
    rig.mount.set_time_reply("02/15/26&00:00:00&+00:00");
    rig.connect();
    CHECK(rig.driver->get_utc_date() == utc(2026, 2, 15, 0, 0, 0));
    rig.driver->set_connected(false);
    rig.mount.set_time_reply("06/15/90&23:59:59&+00:00");
    rig.connect();
    CHECK(rig.driver->get_utc_date() == utc(1990, 6, 15, 23, 59, 59));
}

TEST_CASE("ZWO telescope - a client UTCDate write does not suppress host time on the next connection",
          "[zwo][telescope][unit][mutation]") {
    alpacacore::test::HostClockTrustGuard trusted(true);
    Rig rig(Options{.sync_time = true});
    rig.connect();
    REQUIRE(rig.mount.count(":SMTI") == 1);
    rig.driver->set_utc_date(utc(2026, 2, 15, 1, 2, 3));
    REQUIRE(rig.mount.count(":SMTI") == 2);
    SECTION("disconnect") { rig.driver->set_connected(false); }
    SECTION("lost link") {
        REQUIRE(rig.mount.drop_link());
        rig.await_link_lost();
    }
    rig.connect();
    CHECK(rig.mount.count(":SMTI") == 3);
}

// ---- Site at connect --------------------------------------------------------------------------------------------

TEST_CASE("ZWO telescope - a configured site goes to the mount at connect", "[zwo][telescope][unit][mutation]") {
    Rig rig(Options{10.0, 20.0});
    rig.connect();
    CHECK(rig.mount.count(":SMGE") == 1);
    CHECK(rig.driver->get_site_latitude() == 10.0);
    CHECK(rig.driver->get_site_longitude() == 20.0);
}

TEST_CASE("ZWO telescope - a site with one coordinate configured is read from the mount, not sent",
          "[zwo][telescope][unit][mutation]") {
    for (const auto& options : {Options{10.0, std::nullopt}, Options{std::nullopt, 20.0}}) {
        Rig rig(options);
        rig.connect();
        CHECK(rig.mount.count(":SMGE") == 0);
        CHECK(std::abs(rig.driver->get_site_latitude() - kMountLatitude) < 1e-6);
    }
    Rig rig(Options{std::nullopt, std::nullopt});
    rig.driver->set_site_latitude(10.0);  // offline: a latitude alone
    rig.connect();
    CHECK(rig.mount.count(":SMGE") == 0);
    CHECK(std::abs(rig.driver->get_site_latitude() - kMountLatitude) < 1e-6);
}

TEST_CASE(
    "ZWO telescope - connect and a redundant Connected write each send the site once, and again for the time sync",
    "[zwo][telescope][unit][mutation]") {
    {
        Rig rig;
        rig.connect();
        CHECK(rig.mount.count(":SMGE") == 1);
        rig.driver->set_connected(true);
        CHECK(rig.mount.count(":SMGE") == 2);
    }
    alpacacore::test::HostClockTrustGuard untrusted(false);  // the site goes out, the host time does not
    Rig rig(Options{30.0, -100.0, true});
    rig.connect();
    CHECK(rig.mount.count(":SMGE") == 2);
    rig.driver->set_connected(true);
    CHECK(rig.mount.count(":SMGE") == 4);
}

TEST_CASE("ZWO telescope - connect reads the guide rate three times and no more", "[zwo][telescope][unit][mutation]") {
    Rig rig;
    rig.mount.override_reply(":Ggr", "e1");
    auto& connect = rig.call([&] { rig.driver->set_connected(true); });
    REQUIRE(rig.mount.wait_for_count(":Ggr", 1, kReal));
    REQUIRE(rig.clock.wait_for_waiters(1, kReal));  // the 150 ms retry wait
    rig.clock.advance(150ms);
    REQUIRE(connect.wait_for(kReal) == std::future_status::ready);
    connect.get();
    CHECK(rig.mount.count(":Ggr") == 3);
}

TEST_CASE("ZWO telescope - a connect that fails with no reason says only that it failed",
          "[zwo][telescope][unit][mutation]") {
    FakeTaskClock clock;
    zwo::ConnectionInfo info;
    info.type = zwo::ConnectionType::Serial;  // no port: refused with no reason
    auto driver = zwo::create_zwo_telescope(0, info, clock);
    std::string message;
    CHECK(error_code_of([&] { driver->set_connected(true); }, &message) == AlpacaError::NotConnected);
    CHECK(message == "Failed to connect to ZWO mount");
}

TEST_CASE("ZWO telescope - Connected is false before a connect and until its first measurement",
          "[zwo][telescope][unit][mutation]") {
    Rig rig;
    CHECK_FALSE(rig.driver->get_connected());
    rig.mount.hold_reply(":Ggr");  // the handshake, after the link is up
    auto& connect = rig.call([&] { rig.driver->set_connected(true); });
    REQUIRE(rig.mount.wait_until_held(kReal));
    CHECK_FALSE(rig.driver->get_connected());
    CHECK(error_code_of([&] { (void)rig.driver->get_tracking_rate(); }) == AlpacaError::NotConnected);
    rig.mount.release();
    REQUIRE(connect.wait_for(kReal) == std::future_status::ready);
    connect.get();
    CHECK(rig.driver->get_connected());
}

// ---- Actions and raw commands -----------------------------------------------------------------------------------

TEST_CASE("ZWO telescope - an unknown action is not offered while connected", "[zwo][telescope][unit][mutation]") {
    Rig rig;
    rig.connect();
    CHECK_FALSE(rig.driver->can_action("NoSuchAction"));
}

TEST_CASE("ZWO telescope - with raw motion allowed a motion command goes out blind, as a bool or as a string",
          "[zwo][telescope][unit][mutation]") {
    Rig rig(Options{30.0, -100.0, false, 10000});
    rig.connect();
    rig.driver->set_allow_raw_motion_commands(true);
    const auto start = std::chrono::steady_clock::now();
    CHECK(rig.driver->command_blind(":Q#", false).empty());
    CHECK(std::chrono::steady_clock::now() - start < 5s);  // a reply would take the full 10 s
    CHECK(error_code_of([&] { (void)rig.driver->command_bool(":Te#", false); }) == 0);
    CHECK(error_code_of([&] { (void)rig.driver->command_string(":Te#", false); }) == 0);
}

// ---- Guards -----------------------------------------------------------------------------------------------------

TEST_CASE("ZWO telescope - FindHome, SetPark and Unpark are refused on a faulted link and send nothing",
          "[zwo][telescope][unit][mutation]") {
    Rig rig;
    rig.connect();
    rig.latch_fault();
    CHECK(error_code_of([&] { rig.driver->find_home(); }) == AlpacaError::DriverException);
    CHECK(error_code_of([&] { rig.driver->set_park(); }) == AlpacaError::DriverException);
    CHECK(error_code_of([&] { rig.driver->unpark(); }) == AlpacaError::DriverException);
    CHECK(error_code_of([&] { rig.driver->set_target_declination(10.0); }) == AlpacaError::DriverException);
    CHECK(rig.mount.count(":hC") == 0);
    CHECK(rig.mount.count(":Sd") == 0);
    CHECK(rig.mount.count(":Sp01") == 0);
    CHECK(rig.mount.count(":Spu") == 0);
}

TEST_CASE("ZWO telescope - Park on a faulted link does not stop a running jog first",
          "[zwo][telescope][unit][mutation]") {
    Rig rig;
    rig.connect();
    rig.driver->move_axis(0, 1.0);
    rig.latch_fault();
    const int stops = rig.mount.count(":Qe");
    CHECK(error_code_of([&] { rig.driver->park(); }) == AlpacaError::DriverException);
    CHECK(rig.mount.count(":Qe") == stops);
    CHECK(rig.mount.count(":hP") == 0);
}

// ---- Loss and reconnect -----------------------------------------------------------------------------------------

TEST_CASE("ZWO telescope - a Disconnect after a lost link forgets the loss for offline writes",
          "[zwo][telescope][unit][mutation]") {
    Rig rig;
    rig.connect();
    REQUIRE(rig.mount.drop_link());
    rig.await_link_lost();
    rig.driver->set_connected(false);
    CHECK(error_code_of([&] { rig.driver->set_target_right_ascension(1.0); }) == 0);
}

TEST_CASE("ZWO telescope - a connect whose link drops in the handshake leaves offline writes open",
          "[zwo][telescope][unit][mutation]") {
    for (const char* held : {":Ggr", ":GZ"}) {
        INFO(held);
        Rig rig;
        rig.mount.hold_reply(held);
        auto& connect = rig.call([&] { rig.driver->set_connected(true); });
        REQUIRE(rig.mount.wait_until_held(kReal));
        rig.mount.drop_link(0ms);
        rig.mount.release();
        // The guide-rate read retries after 150 ms on the task clock.
        REQUIRE(rig.clock.drain_until([&] { return connect.wait_for(10ms) == std::future_status::ready; }, 200ms, 20s));
        CHECK(error_code_of([&] { connect.get(); }) != 0);
        CHECK_FALSE(rig.driver->get_connected());
        CHECK(error_code_of([&] { rig.driver->set_target_right_ascension(1.0); }) == 0);
    }
}

// ---- Test seams -------------------------------------------------------------------------------------------------

TEST_CASE("ZWO telescope - each test seam reaches its body or its hook", "[zwo][telescope][unit][mutation]") {
    alpacacore::test::HostClockTrustGuard trusted(true);
    std::mutex m;
    std::vector<std::string> seen;
    const auto note = [&](std::string what) {
        std::lock_guard<std::mutex> lock(m);
        seen.push_back(std::move(what));
    };
    const auto saw = [&](const std::string& what) {
        std::lock_guard<std::mutex> lock(m);
        return std::find(seen.begin(), seen.end(), what) != seen.end();
    };
    const auto spawn = [&](const char* name) {
        return [&, name](std::function<void()> body) {
            note(name);
            return std::thread(std::move(body));
        };
    };
    Rig rig(Options{30.0, -100.0, true});
    zwo::seams_for_testing(*rig.driver).goto_spawn.set(spawn("goto spawn"));
    zwo::seams_for_testing(*rig.driver).teardown_spawn.set(spawn("teardown spawn"));
    zwo::seams_for_testing(*rig.driver).pulse_spawn.set(spawn("pulse spawn"));
    zwo::seams_for_testing(*rig.driver).clock_resync_spawn.set(spawn("resync spawn"));
    zwo::seams_for_testing(*rig.driver).goto_send.set([&](std::string_view label) {
        note("send " + std::string(label));
    });
    zwo::seams_for_testing(*rig.driver).initiator.set([&](std::string_view what) {
        note("init " + std::string(what));
    });
    zwo::seams_for_testing(*rig.driver).clock_resync.set([&](std::string_view stage) {
        note("resync " + std::string(stage));
    });
    zwo::seams_for_testing(*rig.driver).time_sampled.set([&] { note("time sampled"); });
    zwo::seams_for_testing(*rig.driver).stop_verify.set([&](std::string_view what) {
        note("stop " + std::string(what));
    });
    rig.connect();

    rig.driver->on_host_clock_changed(
        alpacacore::util::HostClockEvent{alpacacore::util::HostClockEvent::Kind::Stepped, 3600000ms});
    CHECK(wait_until([&] { return saw("resync done"); }));
    CHECK(saw("resync started"));
    CHECK(saw("resync spawn"));
    rig.driver->pulse_guide(0, 100);  // Dec
    rig.driver->pulse_guide(2, 100);  // RA
    CHECK(wait_until([&] {
        std::lock_guard<std::mutex> lock(m);
        return std::count(seen.begin(), seen.end(), "pulse spawn") == 2;
    }));
    rig.tick(1s);
    rig.driver->slew_to_coordinates_async(12.0, 40.0);
    CHECK(wait_until([&] { return saw("send :MS"); }));
    CHECK(saw("goto spawn"));
    rig.driver->abort_slew();
    CHECK(saw("init AbortSlew"));
    CHECK(wait_until([&] { return saw("stop before_start"); }));
    for (int i = 0; i < 4; ++i) rig.tick(10s);
    CHECK(wait_until([&] { return saw("time sampled"); }));
    rig.driver->set_connected(false);
    CHECK(wait_until([&] { return saw("teardown spawn"); }));
}

// ---- Getter-triggered loss ---------------------------------------------------------------------------------------

// The poll is held inside its ":GU" exchange, so only the member's own link check can find the 30 s of silence.
TEST_CASE("ZWO telescope - a member called once the link has been silent 30 s finds the loss itself",
          "[zwo][telescope][unit][mutation]") {
    struct Member {
        const char* name;
        std::function<void(TelescopeDriver&)> run;
    };
    const std::vector<Member> members = {
        {"ApertureDiameter", [](TelescopeDriver& d) { (void)d.get_aperture_diameter(); }},
        {"ApertureArea", [](TelescopeDriver& d) { (void)d.get_aperture_area(); }},
        {"FocalLength", [](TelescopeDriver& d) { (void)d.get_focal_length(); }},
        {"SlewSettleTime", [](TelescopeDriver& d) { (void)d.get_slew_settle_time(); }},
        {"SlewSettleTime write", [](TelescopeDriver& d) { d.set_slew_settle_time(1); }},
        {"SiteElevation", [](TelescopeDriver& d) { (void)d.get_site_elevation(); }},
        {"TargetDeclination", [](TelescopeDriver& d) { (void)d.get_target_declination(); }},
        {"TargetRightAscension", [](TelescopeDriver& d) { (void)d.get_target_right_ascension(); }},
        {"UTCDate", [](TelescopeDriver& d) { (void)d.get_utc_date(); }},
        {"GuideRate write", [](TelescopeDriver& d) { d.set_guide_rate({kHalfSidereal, kHalfSidereal}); }},
        {"SiteLatitude write", [](TelescopeDriver& d) { d.set_site_latitude(10.0); }},
        {"SiteLongitude write", [](TelescopeDriver& d) { d.set_site_longitude(20.0); }},
        {"TargetDeclination write", [](TelescopeDriver& d) { d.set_target_declination(10.0); }},
        {"TargetRightAscension write", [](TelescopeDriver& d) { d.set_target_right_ascension(1.0); }},
    };
    for (const auto& member : members) {
        INFO(member.name);
        alpacacore::test::CaseWatchdog watchdog(60s);
        Rig rig(Options{30.0, -100.0, false, 10000});
        rig.connect();
        rig.mount.hold_reply(":GU");
        rig.clock.advance(250ms);
        REQUIRE(rig.mount.wait_until_held(kReal));
        rig.clock.advance(30s);
        // A write that missed the loss would wait for the held exchange: run it apart, then let the mount answer.
        auto result = std::async(std::launch::async, [&] { return error_code_of([&] { member.run(*rig.driver); }); });
        static_cast<void>(result.wait_for(kReal));
        rig.mount.release();
        CHECK(result.get() == AlpacaError::NotConnected);
    }
}

// ---- Pulses, guards and gates ------------------------------------------------------------------------------------

TEST_CASE("ZWO telescope - SetPark and Unpark end a running guide pulse", "[zwo][telescope][unit][mutation]") {
    Rig rig;
    rig.connect();
    rig.driver->pulse_guide(0, 3000);
    REQUIRE(rig.driver->get_is_pulse_guiding());
    rig.driver->set_park();
    CHECK_FALSE(rig.driver->get_is_pulse_guiding());
    rig.driver->pulse_guide(2, 3000);
    REQUIRE(rig.driver->get_is_pulse_guiding());
    rig.driver->unpark();
    CHECK_FALSE(rig.driver->get_is_pulse_guiding());
}

TEST_CASE("ZWO telescope - SetPark is accepted at once after an AbortSlew at rest", "[zwo][telescope][unit]") {
    Rig rig;
    rig.connect();
    rig.driver->abort_slew();
    REQUIRE_FALSE(rig.driver->get_slewing());
    CHECK_NOTHROW(rig.driver->set_park());
}

TEST_CASE("ZWO telescope - SetPark is refused while the polled status moves", "[zwo][telescope][unit]") {
    Rig rig;
    rig.connect();
    rig.mount.set_moving(true);  // a slew the driver did not start
    rig.tick();
    REQUIRE(rig.driver->get_slewing());
    CHECK(error_code_of([&] { rig.driver->set_park(); }) == AlpacaError::InvalidOperation);
    rig.mount.set_moving(false);
    rig.tick();
    REQUIRE_FALSE(rig.driver->get_slewing());
    CHECK_NOTHROW(rig.driver->set_park());
}

TEST_CASE("ZWO telescope - a sync refused on a faulted link publishes no target", "[zwo][telescope][unit][mutation]") {
    Rig rig;
    rig.connect();
    rig.latch_fault();
    CHECK(error_code_of([&] { rig.driver->sync_to_coordinates(1.0, 10.0); }) == AlpacaError::DriverException);
    CHECK(error_code_of([&] { rig.driver->set_target_right_ascension(1.0); }) == AlpacaError::DriverException);
    CHECK(error_code_of([&] { rig.driver->set_tracking_rate(1); }) == AlpacaError::DriverException);
    CHECK(rig.mount.count(":SMMC") == 0);
    CHECK(rig.mount.count(":Sr") == 0);
    CHECK(rig.mount.count(":TL") == 0);
    rig.mount.override_reply(":GU", "", 0);
    rig.tick();
    REQUIRE(rig.driver->get_link_fault().empty());
    CHECK(error_code_of([&] { (void)rig.driver->get_target_right_ascension(); }) == AlpacaError::InvalidOperation);
}

TEST_CASE("ZWO telescope - DestinationSideOfPier before a connect is NotConnected",
          "[zwo][telescope][unit][mutation]") {
    Rig rig;
    CHECK(error_code_of([&] { (void)rig.driver->get_destination_side_of_pier(1.0, 10.0); }) ==
          AlpacaError::NotConnected);
}

TEST_CASE("ZWO telescope - current and destination pier sides subtract RA from local sidereal time",
          "[zwo][telescope][unit][mutation]") {
    Rig rig(Options{.longitude = 0.0});
    rig.connect();
    // At Greenwich the sidereal time is about 3.7 hours. Adding RA puts both targets on one side.
    rig.driver->set_utc_date(utc(2000, 1, 1, 21, 0, 0));
    const double lst = rig.driver->get_sidereal_time();
    REQUIRE(lst > 3.0);
    REQUIRE(lst < 4.0);
    for (const auto& [ra, side] : {std::pair{2.0, 0}, std::pair{6.0, 1}}) {
        CAPTURE(ra);
        rig.mount.set_position(ra, 20.0);
        rig.tick();
        CHECK(rig.driver->get_side_of_pier() == side);
        CHECK(rig.driver->get_destination_side_of_pier(ra, 20.0) == side);
    }
}

TEST_CASE("ZWO telescope - a sync while parked is refused as parked", "[zwo][telescope][unit][mutation]") {
    Rig rig;
    rig.mount.override_reply(":Gps", "", 0);  // this mount answers ":Gps"
    rig.mount.set_park_state(2);
    rig.connect();
    REQUIRE(rig.driver->get_at_park());
    CHECK(error_code_of([&] { rig.driver->sync_to_coordinates(12.0, 45.0); }) == AlpacaError::InvalidWhileParked);
    CHECK(rig.mount.count(":SMMC") == 0);
}

TEST_CASE("ZWO telescope - a guide rate whose Dec rate is out of range is refused",
          "[zwo][telescope][unit][mutation]") {
    Rig rig;
    CHECK(error_code_of([&] { rig.driver->set_guide_rate({kHalfSidereal, -0.001}); }) == AlpacaError::InvalidValue);
}

TEST_CASE("ZWO telescope - a connected site write sends both coordinates and keeps them",
          "[zwo][telescope][unit][mutation]") {
    Rig rig;  // configured at 30, -100
    rig.connect();
    const int writes = rig.mount.count(":SMGE");
    rig.driver->set_site_latitude(10.0);
    CHECK(rig.mount.count(":SMGE") == writes + 1);
    CHECK(rig.last(":SMGE") == ":SMGE+10*00:00&+100*00:00");
    CHECK(rig.driver->get_site_latitude() == 10.0);
    CHECK(rig.driver->get_site_longitude() == -100.0);
    rig.driver->set_site_longitude(20.0);
    CHECK(rig.mount.count(":SMGE") == writes + 2);
    CHECK(rig.last(":SMGE") == ":SMGE+10*00:00&-020*00:00");
    CHECK(rig.driver->get_site_latitude() == 10.0);
    CHECK(rig.driver->get_site_longitude() == 20.0);
}

TEST_CASE("ZWO telescope - a site read from the mount at one connect is sent back at the next",
          "[zwo][telescope][unit][mutation]") {
    Rig rig(Options{std::nullopt, std::nullopt});
    rig.connect();
    REQUIRE(rig.mount.count(":SMGE") == 0);
    const double latitude = rig.driver->get_site_latitude();
    const double longitude = rig.driver->get_site_longitude();
    rig.driver->set_connected(false);
    rig.connect();
    CHECK(rig.mount.count(":SMGE") == 1);
    CHECK(rig.driver->get_site_latitude() == latitude);
    CHECK(rig.driver->get_site_longitude() == longitude);
}

// ---- MoveAxis ----------------------------------------------------------------------------------------------------

TEST_CASE("ZWO telescope - a MoveAxis whose cap cannot start stops the mount", "[zwo][telescope][unit][mutation]") {
    Rig rig;
    zwo::seams_for_testing(*rig.driver).move_axis_cap_spawn.set([](std::function<void()>) -> std::thread {
        throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again), "no thread");
    });
    rig.connect();
    const auto before = rig.stops();
    CHECK(error_code_of([&] { rig.driver->move_axis(0, 1.0); }) != 0);
    CHECK(rig.stops() == before + 1);
    CHECK_NOTHROW(rig.driver->pulse_guide(2, 100));  // the failed jog no longer owns RA
}

TEST_CASE("ZWO telescope - a verified cap stop releases only its own axis for guiding",
          "[zwo][telescope][unit][mutation]") {
    const int axis = GENERATE(0, 1);
    CAPTURE(axis);
    Rig rig;
    rig.connect();
    rig.start_capped_jog(axis);
    for (int i = 0; i < 10; ++i) rig.tick(4s);
    rig.start_capped_jog(1 - axis);  // still jogging when the first cap expires at 60 s
    const auto before = rig.stops();
    for (int i = 0; i < 4; ++i) rig.tick(4s);
    rig.await_cap_result("the driver stopped it");
    CHECK(rig.stops() == before);
    CHECK(rig.mount.jogging());
    CHECK(error_code_of([&] { rig.driver->pulse_guide(axis == 0 ? 0 : 2, 100); }) == AlpacaError::InvalidOperation);
    CHECK_NOTHROW(rig.driver->pulse_guide(axis == 0 ? 2 : 0, 100));
    rig.driver->abort_slew();
}

// #2651: the cap stop of the Dec axis verifies on the Dec reading alone (altitude on an alt-az mount). A status that
// reads stopped while that reading still moves is not a verified stop.
TEST_CASE("ZWO telescope - a Dec cap stop whose axis still moves is not verified", "[zwo][telescope][unit][mutation]") {
    const bool alt_az = GENERATE(false, true);
    CAPTURE(alt_az);
    Rig rig;
    rig.mount.set_alt_az(alt_az);
    rig.mount.set_second_axis_drift(0.05);  // 180 arcsec per read while the Dec jog runs
    rig.mount.set_ignore_axis_stops(true);
    rig.connect();
    rig.start_capped_jog(1);
    rig.mount.ignore_stops(20);                             // nor does ":Q" stop it
    rig.mount.override_reply(":GU", alt_az ? "NZ" : "NG");  // while the status reads stopped
    for (int i = 0; i < 15; ++i) rig.tick(4s);
    rig.await_cap_result(alpacacore::util::kStopNotVerifiedText);
    rig.mount.set_ignore_axis_stops(false);
    rig.mount.ignore_stops(0);
    rig.mount.override_reply(":GU", "", 0);
}

// ---- Reconnect state ---------------------------------------------------------------------------------------------

TEST_CASE("ZWO telescope - a reconnect after a lost faulted link starts healthy and with no stale telemetry",
          "[zwo][telescope][unit][mutation]") {
    Rig rig;
    rig.connect();
    REQUIRE(rig.driver->get_right_ascension() == 12.0);
    rig.latch_fault();
    REQUIRE(rig.mount.drop_link());
    rig.await_link_lost();
    rig.mount.override_reply(":GU", "", 0);
    rig.mount.override_reply(":GR", "e1");  // the connect's first status read works, its position read fails
    rig.driver->set_connected(true);
    REQUIRE(rig.driver->get_connected());
    CHECK(rig.driver->get_link_fault().empty());
    rig.driver->move_axis(0, 0.0);  // publishes the command-side frame
    CHECK(error_code_of([&] { (void)rig.driver->get_right_ascension(); }) == AlpacaError::DriverException);
    rig.mount.override_reply(":GR", "", 0);
}

TEST_CASE("ZWO telescope - each real connect warns once that the host clock is not trusted",
          "[zwo][telescope][unit][mutation]") {
    alpacacore::test::HostClockTrustGuard untrusted(false);
    std::atomic<int> warnings{0};
    alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Warn,
                                       [&](alpacacore::logging::LogLevel level, std::string_view message) {
                                           if (level == alpacacore::logging::LogLevel::Warn &&
                                               message.find("Host clock is not trusted") != std::string_view::npos)
                                               ++warnings;
                                       });
    Rig rig(Options{30.0, -100.0, true});
    rig.connect();
    CHECK(warnings.load() == 1);
    rig.driver->set_connected(false);
    rig.connect();
    CHECK(warnings.load() == 2);
}

// ---- Host clock re-sync with no test hook ------------------------------------------------------------------------

TEST_CASE("ZWO telescope - a host clock change re-syncs the mount with no test hook set",
          "[zwo][telescope][unit][mutation]") {
    alpacacore::test::HostClockTrustGuard untrusted(false);
    Rig rig(Options{30.0, -100.0, true});
    rig.mount.set_time_reply("01/02/26&03:04:05&+00:00");
    rig.connect();
    REQUIRE(rig.mount.count(":SMTI") == 0);  // untrusted: the anchor is the mount clock
    alpacacore::test::HostClockTrustGuard trusted(true);
    rig.driver->on_host_clock_changed(
        alpacacore::util::HostClockEvent{alpacacore::util::HostClockEvent::Kind::BecameTrusted, 0ms});
    REQUIRE(wait_until([&] { return rig.mount.count(":SMTI") == 1; }));
    CHECK(wait_until([&] {
        const auto off = rig.driver->get_utc_date() - std::chrono::system_clock::now();
        return off < 60s && off > -60s;
    }));
}

TEST_CASE("ZWO telescope - a host clock change seen during a connect is acted on when it ends, and only then",
          "[zwo][telescope][unit][mutation]") {
    alpacacore::test::HostClockTrustGuard trusted(true);
    Rig rig(Options{30.0, -100.0, true});
    rig.connect();
    // The connect's own time sync, and no re-sync after it (a re-sync would follow within this bound).
    CHECK_FALSE(wait_until([&] { return rig.mount.count(":SMTI") > 1; }, 300ms));
    rig.driver->set_connected(false);
    rig.mount.hold_reply(":Ggr");
    auto& connect = rig.call([&] { rig.driver->set_connected(true); });
    REQUIRE(rig.mount.wait_until_held(kReal));
    rig.driver->on_host_clock_changed(
        alpacacore::util::HostClockEvent{alpacacore::util::HostClockEvent::Kind::Stepped, 3600000ms});
    rig.mount.release();
    REQUIRE(connect.wait_for(kReal) == std::future_status::ready);
    connect.get();
    CHECK(wait_until([&] { return rig.mount.count(":SMTI") == 3; }));
}

// ---- Tracking, optics and targets --------------------------------------------------------------------------------

TEST_CASE("ZWO telescope - a Tracking write is kept from the status read after it, or from the write when that fails",
          "[zwo][telescope][unit][mutation]") {
    Rig rig;
    rig.connect();
    // The write is refused but the status read after it shows tracking on: Tracking is on, no error.
    rig.mount.set_tracking(false);
    rig.tick();
    REQUIRE_FALSE(rig.driver->get_tracking());
    rig.mount.set_tracking(true);
    rig.mount.override_reply(":Te", "e2", 1);
    CHECK(error_code_of([&] { rig.driver->set_tracking(true); }) == 0);
    CHECK(rig.driver->get_tracking());
    // Tracking off, read back from the status.
    rig.driver->set_tracking(false);
    CHECK_FALSE(rig.driver->get_tracking());
    // Tracking on, kept from the write when the status read after it fails.
    rig.mount.override_reply(":GU", "e1", 1);
    rig.driver->set_tracking(true);
    CHECK(rig.driver->get_tracking());
    rig.mount.override_reply(":GU", "e1", 1);
    rig.driver->set_tracking(false);
    CHECK_FALSE(rig.driver->get_tracking());
}

TEST_CASE("ZWO telescope - an optic or settle time of zero is accepted", "[zwo][telescope][unit][mutation]") {
    Rig rig;
    CHECK_NOTHROW(rig.driver->set_aperture_diameter(0.0));
    CHECK_NOTHROW(rig.driver->set_focal_length(0.0));
    rig.connect();
    CHECK_NOTHROW(rig.driver->set_slew_settle_time(0));
    CHECK(rig.driver->get_slew_settle_time() == 0);
}

TEST_CASE("ZWO telescope - a target write while connected goes to the mount", "[zwo][telescope][unit][mutation]") {
    Rig rig;
    rig.connect();
    rig.driver->set_target_declination(10.0);
    CHECK(rig.mount.count(":Sd") == 1);
}

// ---- Pulse guiding -----------------------------------------------------------------------------------------------

TEST_CASE("ZWO telescope - a guide pulse logs the position it starts from", "[zwo][telescope][unit][mutation]") {
    std::atomic<int> seen{0};
    alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Debug,
                                       [&](alpacacore::logging::LogLevel, std::string_view message) {
                                           if (message.rfind("PulseGuide pre dir=", 0) == 0) ++seen;
                                       });
    Rig rig;
    rig.connect();
    rig.driver->pulse_guide(0, 100);
    CHECK(seen.load() == 1);
}

TEST_CASE("ZWO telescope - a guide pulse moves the reported position by its rate and length, south lowering Dec",
          "[zwo][telescope][unit][mutation]") {
    Rig rig;
    rig.connect();
    const double dec = rig.driver->get_declination();
    const double step = 0.5 * 360.0 / 86164.0905 * 2.0;  // the mount's 0.5x guide rate for 2 s
    rig.driver->pulse_guide(0, 2000);                    // north
    CHECK(std::abs(rig.driver->get_declination() - (dec + step)) < 1e-4);
    rig.driver->abort_slew();
    rig.driver->pulse_guide(1, 2000);  // south
    CHECK(std::abs(rig.driver->get_declination() - (dec - step)) < 1e-4);
    rig.driver->abort_slew();
}

TEST_CASE("ZWO telescope - a guide pulse whose drain cannot start is refused, and the next one starts a drain",
          "[zwo][telescope][unit][mutation]") {
    std::atomic<bool> refuse{true};
    Rig rig;
    zwo::seams_for_testing(*rig.driver).pulse_spawn.set([&](std::function<void()> body) {
        if (refuse.exchange(false)) throw AlpacaException("no thread for the drain", AlpacaError::DriverException);
        return std::thread(std::move(body));
    });
    rig.connect();
    CHECK(error_code_of([&] { rig.driver->pulse_guide(0, 100); }) == AlpacaError::DriverException);
    rig.driver->pulse_guide(1, 100);  // opposite direction on the same axis
    REQUIRE(rig.mount.wait_for_count(":Mg", 1, kReal));
    CHECK(rig.last(":Mg") == ":Mgs0100");  // never send the refused north pulse
}

TEST_CASE("ZWO telescope - a drain that has emptied its queue lets the next pulse start one",
          "[zwo][telescope][unit][mutation]") {
    Rig rig;
    rig.connect();
    rig.driver->pulse_guide(0, 100);
    REQUIRE(rig.mount.wait_for_count(":Mg", 1, kReal));
    for (int i = 0; i < 8; ++i) rig.tick(250ms);  // the step, its reconciliation and the 500 ms hold
    REQUIRE_FALSE(rig.driver->get_is_pulse_guiding());
    rig.driver->pulse_guide(0, 100);
    // The reconciliation is a real exchange, so on a busy host the first drain can start its hold only after those
    // ticks. This pulse then waits for that hold, which needs the clock to move on.
    CHECK(rig.clock.drain_until([&] { return rig.mount.count(":Mg") >= 2; }, 250ms, kReal));
}

// A ConformU-mode mount moves on ":Mg" on the task clock, so the pulse's reconciliation reads where it went.
TEST_CASE("ZWO telescope - a guide pulse the mount carried out is counted once, not twice",
          "[zwo][telescope][unit][mutation]") {
    FakeTaskClock clock;
    auto config = FakeZwoMount::conformu_motion_config();
    const auto base = std::chrono::system_clock::now();
    config.clock = [&clock, base] {
        return base + std::chrono::duration_cast<std::chrono::system_clock::duration>(clock.now().time_since_epoch());
    };
    FakeZwoMount mount(clock, config);
    REQUIRE(mount.ok());
    zwo::ConnectionInfo info;
    info.type = zwo::ConnectionType::Network;
    info.host = "127.0.0.1";
    info.tcp_port = mount.port();
    auto driver = zwo::create_zwo_telescope_with_site(0, info, -33.856784, 151.215297, {}, false, clock);
    driver->set_connected(true);
    REQUIRE(clock.wait_for_waiters(1, kReal));
    driver->set_tracking(true);
    const auto settle = [&](std::chrono::milliseconds total) {
        for (auto left = total; left > 0ms; left -= 250ms) {
            REQUIRE(clock.wait_for_waiters(1, kReal));
            clock.advance(250ms);
            REQUIRE(clock.wait_for_woken_settled(kReal));
        }
    };
    settle(500ms);
    const double step = 0.5 * FakeMountMotionModel::kSiderealDegPerSec * 2.0;  // 0.5x sidereal for 2 s
    // One 2 s pulse: once its ":Mg" is out and the drain waits on its step, the step's end wakes the drain, which
    // reads the position and rebases while its window is still open (the poll stays paused), then waits its hold.
    const auto pulse = [&](int direction, int sent) {
        driver->pulse_guide(direction, 2000);
        REQUIRE(mount.wait_for_count(":Mg", sent, kReal));
        REQUIRE(clock.wait_for_waiters(2, kReal));  // the poll and the drain
        clock.advance(2000ms);
        REQUIRE(clock.wait_for_woken_settled(kReal));
        settle(1000ms);
        REQUIRE_FALSE(driver->get_is_pulse_guiding());
    };
    const double dec = driver->get_declination();
    pulse(0, 1);  // north
    CHECK(std::abs(driver->get_declination() - (dec + step)) < 3.0 / 3600.0);
    const double ra = driver->get_right_ascension();
    pulse(2, 2);  // east
    CHECK(std::abs(driver->get_right_ascension() - (ra + step / 15.0)) < 3.0 / 3600.0);
    driver.reset();
}

// ---- GOTO --------------------------------------------------------------------------------------------------------

TEST_CASE("ZWO telescope - a GOTO error is retried with the site and time only for :MS e7, and logged by kind",
          "[zwo][telescope][unit][mutation]") {
    std::mutex m;
    std::vector<std::pair<alpacacore::logging::LogLevel, std::string>> lines;
    alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Info,
                                       [&](alpacacore::logging::LogLevel level, std::string_view message) {
                                           std::lock_guard<std::mutex> lock(m);
                                           lines.emplace_back(level, std::string(message));
                                       });
    const auto logged = [&](alpacacore::logging::LogLevel level, const std::string& start) {
        std::lock_guard<std::mutex> lock(m);
        return std::any_of(lines.begin(), lines.end(),
                           [&](const auto& line) { return line.first == level && line.second.rfind(start, 0) == 0; });
    };
    const auto goto_fails = [&](Rig& rig) {
        rig.driver->slew_to_coordinates_async(12.0, 40.0);
        std::string message;
        CHECK(wait_until([&] {
            return error_code_of([&] { (void)rig.driver->get_slewing(); }, &message) == AlpacaError::DriverException;
        }));
        return message;
    };
    {
        Rig rig;
        rig.connect();
        rig.mount.override_reply(":Sr", "e7", 1);  // not :MS: no site and time retry
        CHECK(goto_fails(rig).find(":Sr failed with mount error e7") != std::string::npos);
        rig.mount.override_reply(":Sr", "e5", 1);  // not :MS: a plain GOTO failure
        rig.driver->abort_slew();
        (void)goto_fails(rig);
        CHECK(logged(alpacacore::logging::LogLevel::Warn, "GOTO failed: :Sr failed with mount error e5"));
        CHECK_FALSE(logged(alpacacore::logging::LogLevel::Info, "GOTO rejected by mount (e5"));
    }
    {
        Rig rig;
        rig.connect();
        rig.mount.reject_goto("e5", 1);
        (void)goto_fails(rig);
        CHECK(logged(alpacacore::logging::LogLevel::Info, "GOTO rejected by mount (e5: target under horizon)"));
        rig.mount.reject_goto("e3", 1);
        rig.driver->abort_slew();
        (void)goto_fails(rig);
        CHECK(logged(alpacacore::logging::LogLevel::Warn, "GOTO failed: :MS failed with mount error e3"));
    }
}

TEST_CASE("ZWO telescope - a GOTO whose body cannot start gives back the slew window and leaves no GOTO",
          "[zwo][telescope][unit][mutation]") {
    std::atomic<bool> refuse{false};
    Rig rig;
    zwo::seams_for_testing(*rig.driver).goto_spawn.set([&](std::function<void()> body) {
        if (refuse.load()) throw AlpacaException("no thread for the GOTO", AlpacaError::DriverException);
        return std::thread(std::move(body));
    });
    rig.connect();
    // Opens a 2 s slew window. The slew stops the jog and leaves the window. Not a FindHome: its record stays (#4051),
    // so the poll would land it and end the window.
    rig.driver->move_axis(0, 1.0);
    refuse = true;
    CHECK(error_code_of([&] { rig.driver->slew_to_coordinates_async(12.0, 40.0); }) == AlpacaError::DriverException);
    rig.tick();                        // the poll publishes the mount's own status again
    CHECK(rig.driver->get_slewing());  // the jog's window, given back
    for (int i = 0; i < 6; ++i) rig.tick(1s);
    REQUIRE_FALSE(rig.driver->get_slewing());
    CHECK(error_code_of([&] { rig.driver->slew_to_coordinates_async(12.0, 40.0); }) == AlpacaError::DriverException);
    // No GOTO is left in flight: a guide pulse is not refused as one, before the poll reads the mount again.
    CHECK(error_code_of([&] { rig.driver->pulse_guide(0, 100); }) == 0);
}

TEST_CASE("ZWO telescope - a GOTO that comes to rest far from its target fails", "[zwo][telescope][unit][mutation]") {
    // 1 h of RA at Dec 0 (15 degrees), and 10975 s of RA (about 3 h), each far past the 600 arcsec landing limit.
    for (const double off : {1.0, 10975.0 / 3600.0}) {
        INFO(off);
        Rig rig;
        rig.connect();
        rig.driver->slew_to_coordinates_async(6.0, 0.0);
        // The fake records :MS before it moves. Wait until the driver processed the acceptance.
        REQUIRE(rig.gotos.ended());
        REQUIRE(rig.mount.count(":MS") == 1);
        rig.mount.set_position(6.0 + off, 0.0);
        std::string message;
        for (int i = 0; i < 40 && error_code_of([&] { (void)rig.driver->get_slewing(); }, &message) == 0; ++i)
            rig.tick();
        CHECK(message.find("The slew failed: the mount stopped") != std::string::npos);
    }
}

// A GOTO body that a newer GOTO superseded while its ":Sr" was on the wire leaves the newer GOTO's state alone, and
// the newer body waits for that call before it sends.
TEST_CASE("ZWO telescope - a superseded GOTO body leaves the newer GOTO alone", "[zwo][telescope][unit][mutation]") {
    alpacacore::test::Latch held;
    std::atomic<int> sr{0};
    Rig rig;
    zwo::seams_for_testing(*rig.driver).goto_send.set([&](std::string_view label) {
        if (label == ":Sr" && sr.fetch_add(1) == 0) held.block();
    });
    rig.mount.set_land_short_by(3600.0);  // 1 degree short: a landing check fails the GOTO
    rig.connect();
    rig.driver->slew_to_coordinates_async(6.0, 40.0);
    REQUIRE(held.wait_entered());
    const int site_writes = rig.mount.count(":SMGE");
    rig.driver->slew_to_coordinates_async(7.0, 40.0);
    // The newer body waits at the send gate while the older call is on the wire.
    CHECK_FALSE(wait_until([&] { return rig.mount.count(":SMGE") > site_writes; }, 300ms));
    held.release();
    REQUIRE(rig.mount.wait_for_count(":MS", 1, kReal));
    REQUIRE(rig.gotos.ended());
    std::string message;
    for (int i = 0; i < 40 && error_code_of([&] { (void)rig.driver->get_slewing(); }, &message) == 0; ++i) rig.tick();
    CHECK(message.find("The slew failed: the mount stopped") != std::string::npos);
}

TEST_CASE("ZWO telescope - a GOTO resends the pending site and only reads it when none is known",
          "[zwo][telescope][unit][mutation]") {
    Rig rig;  // configured at 30, -100
    rig.connect();
    const int reads = rig.mount.count(":GMGE");
    const int writes = rig.mount.count(":SMGE");
    rig.driver->slew_to_coordinates_async(12.0, 40.0);
    REQUIRE(rig.mount.wait_for_count(":MS", 1, kReal));
    REQUIRE(rig.gotos.ended());
    CHECK(rig.mount.count(":GMGE") == reads);
    CHECK(rig.mount.count(":SMGE") == writes + 1);
    CHECK(rig.last(":SMGE") == ":SMGE+30*00:00&+100*00:00");
    CHECK(rig.driver->get_site_longitude() == -100.0);
}

TEST_CASE("ZWO telescope - a GOTO with one pending site coordinate sends the site it knows",
          "[zwo][telescope][unit][mutation]") {
    for (const bool latitude_only : {false, true}) {
        INFO(latitude_only);
        Rig rig(Options{std::nullopt, std::nullopt});
        if (latitude_only) {
            rig.driver->set_site_latitude(10.0);
        } else {
            rig.driver->set_site_longitude(20.0);
        }
        rig.connect();  // reads the mount's site: one coordinate is still pending
        rig.driver->slew_to_coordinates_async(12.0, 40.0);
        REQUIRE(rig.mount.wait_for_count(":MS", 1, kReal));
        REQUIRE(rig.gotos.ended());
        rig.tick();
        CHECK(error_code_of([&] { (void)rig.driver->get_slewing(); }) == 0);
    }
}

TEST_CASE("ZWO telescope - a GOTO on a trusted host clock moves UTCDate to the host time it sends",
          "[zwo][telescope][unit][mutation]") {
    alpacacore::test::HostClockTrustGuard trusted(true);
    Rig rig;  // syncTimeOnConnect off: the connect takes the mount clock
    rig.mount.set_time_reply("01/02/26&03:04:05&+00:00");
    rig.connect();
    REQUIRE(rig.driver->get_utc_date() == utc(2026, 1, 2, 3, 4, 5));
    rig.driver->slew_to_coordinates_async(12.0, 40.0);
    REQUIRE(rig.mount.wait_for_count(":MS", 1, kReal));
    REQUIRE(rig.gotos.ended());
    const auto off = rig.driver->get_utc_date() - std::chrono::system_clock::now();
    CHECK(off < 60s);
    CHECK(off > -60s);
}

// ---- Sync --------------------------------------------------------------------------------------------------------

TEST_CASE("ZWO telescope - a second sync to the same point is bounded from the position the first one set",
          "[zwo][telescope][unit][mutation]") {
    Rig rig;  // the mount keeps its position on a sync: the driver keeps the offset
    rig.connect();
    const double ra = rig.driver->get_right_ascension();
    const double dec = rig.driver->get_declination();
    rig.driver->sync_to_coordinates(ra + 0.3, dec);  // 4.5 degrees of RA
    CHECK(error_code_of([&] { rig.driver->sync_to_coordinates(ra + 0.3, dec); }) == 0);
    rig.driver->sync_to_coordinates(ra + 0.3, dec + 3.0);
    CHECK(error_code_of([&] { rig.driver->sync_to_coordinates(ra + 0.3, dec + 3.0); }) == 0);
}

TEST_CASE("ZWO telescope - a completed Unpark or a pulse and abort still supersede a settling Sync",
          "[zwo][telescope][unit][mutation]") {
    Rig rig;
    rig.mount.set_position(6.0, -15.0);
    rig.connect();
    rig.mount.override_reply(":SMMC", "e4", 1);
    auto& sync = rig.call([&] { rig.driver->sync_to_coordinates(6.0, -15.0); });
    REQUIRE(rig.mount.wait_for_count(":SMMC", 1, kReal));
    REQUIRE(rig.clock.wait_for_waiters(2, kReal));  // the poll and the Sync's settle wait
    // Two changes to the ownership counter must never give the Sync back its original value.
    SECTION("Unpark starts and finishes") { rig.driver->unpark(); }
    SECTION("a pulse starts and is aborted") {
        rig.driver->pulse_guide(0, 100);
        rig.driver->abort_slew();
    }
    REQUIRE(rig.clock.drain_until([&] { return sync.wait_for(10ms) == std::future_status::ready; }, 200ms, kReal));
    CHECK(error_code_of([&] { sync.get(); }) == AlpacaError::InvalidOperation);
    CHECK(rig.mount.count(":SMMC") == 1);
}

// ---- Stop checks -------------------------------------------------------------------------------------------------

TEST_CASE("ZWO telescope - a new slew ends an AbortSlew stop check that is still resending, an Unpark does not",
          "[zwo][telescope][unit][mutation]") {
    for (const bool unpark : {false, true}) {
        INFO(unpark);
        Rig rig;
        rig.connect();
        rig.driver->move_axis(1, 1.0);
        rig.mount.ignore_stops(10);  // the stop and its resends stop nothing: the jog runs on
        rig.driver->abort_slew();
        // The stop check's body can still be on its way to the clock: step_until() waits for it before each step.
        const auto run_checks = [&](std::chrono::nanoseconds limit, const std::function<bool()>& done) {
            return alpacacore::test::step_until(rig.clock, done, {.step = 250ms, .limit = limit, .rendezvous = kReal});
        };
        CHECK_FALSE(run_checks(1500ms, [] { return false; }));
        if (unpark) {
            rig.driver->unpark();  // moves nothing, so the stop is still wanted (#3921)
        } else {
            rig.driver->slew_to_coordinates_async(12.0, 40.0);
        }
        const auto after = rig.stops();
        CHECK(run_checks(4s, [&] { return rig.stops() > after; }) == unpark);
        rig.mount.ignore_stops(0);
        rig.driver->abort_slew();
    }
}

TEST_CASE("ZWO telescope - the home deadline leaves a pending AbortSlew to send the stop",
          "[zwo][telescope][unit][mutation]") {
    alpacacore::test::Latch held;
    Rig rig;
    zwo::seams_for_testing(*rig.driver).initiator.set([&](std::string_view label) {
        if (label == "AbortSlew") held.block();
    });
    rig.connect();
    rig.mount.set_slew_duration(30min);
    rig.driver->find_home();
    for (int i = 0; i < 74; ++i) rig.tick(4s);
    const auto before = rig.stops();
    auto& abort = rig.call([&] { rig.driver->abort_slew(); });
    REQUIRE(held.wait_entered());
    rig.tick(4s);  // the 300 s bound passes while AbortSlew owns the initiator lock
    CHECK(rig.stops() == before);
    held.release();
    REQUIRE(abort.wait_for(kReal) == std::future_status::ready);
    abort.get();
    CHECK(rig.stops() == before + 1);
}

TEST_CASE("ZWO telescope - a FindHome past its bound is stopped once", "[zwo][telescope][unit][mutation]") {
    Rig rig;
    rig.connect();
    rig.mount.set_slew_duration(std::chrono::minutes(30));
    rig.driver->find_home();
    rig.mount.ignore_stops(100);                // the home runs on through every stop
    for (int i = 0; i < 80; ++i) rig.tick(4s);  // 320 s: past the 300 s home-search bound
    // The stop verifier starts on its own thread. Wait for its final error before counting the stops.
    REQUIRE(rig.clock.drain_until(
        [&] {
            std::string message;
            const int code = error_code_of([&] { (void)rig.driver->get_slewing(); }, &message);
            return code == AlpacaError::DriverException &&
                   message.find(alpacacore::util::kStopNotVerifiedText) != std::string::npos;
        },
        1s, kReal));
    REQUIRE(rig.stops() == alpacacore::util::kStopResendRounds);
    const auto after = rig.stops();
    for (int i = 0; i < 20; ++i) rig.tick(4s);
    CHECK(rig.stops() == after);
    rig.mount.ignore_stops(0);
    rig.driver->abort_slew();
}

// ---- Park and home flags -----------------------------------------------------------------------------------------

TEST_CASE("ZWO telescope - a jog or a FindHome from home reads AtHome false at once",
          "[zwo][telescope][unit][mutation]") {
    Rig rig;
    rig.connect();
    rig.driver->find_home();
    for (int i = 0; i < 6; ++i) rig.tick(1s);
    REQUIRE(rig.driver->get_at_home());
    rig.driver->find_home();
    CHECK_FALSE(rig.driver->get_at_home());
    for (int i = 0; i < 6; ++i) rig.tick(1s);
    REQUIRE(rig.driver->get_at_home());
    rig.driver->move_axis(0, 1.0);
    CHECK_FALSE(rig.driver->get_at_home());
    rig.driver->abort_slew();
}

// ---- Telemetry ---------------------------------------------------------------------------------------------------

TEST_CASE("ZWO telescope - a status read whose position read fails still keeps its tracking state",
          "[zwo][telescope][unit][mutation]") {
    Rig rig;
    rig.connect();
    rig.mount.set_tracking(false);
    rig.mount.override_reply(":GR", "e1");
    rig.tick();
    rig.driver->move_axis(0, 0.0);  // publishes the command-side frame from the cached tracking state
    CHECK_FALSE(rig.driver->get_tracking());
    rig.mount.override_reply(":GR", "", 0);
}

TEST_CASE("ZWO telescope - a latched fault logs once at ERROR and a healthy poll logs no restore",
          "[zwo][telescope][unit][mutation]") {
    std::atomic<int> compromised{0};
    std::atomic<int> restored{0};
    alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Info, [&](alpacacore::logging::LogLevel level,
                                                                                std::string_view message) {
        if (level == alpacacore::logging::LogLevel::Error && message.rfind("Mount communications compromised", 0) == 0)
            ++compromised;
        if (message == "Mount communications restored") ++restored;
    });
    Rig rig;
    rig.connect();
    rig.tick();
    CHECK(restored.load() == 0);
    rig.latch_fault();
    CHECK(compromised.load() == 1);
    rig.mount.override_reply(":GU", "", 0);
    rig.tick();
    CHECK(restored.load() == 1);
}

TEST_CASE("ZWO telescope - the poll releases the port of a lost link", "[zwo][telescope][unit][mutation]") {
    Rig rig;
    rig.connect();
    rig.driver->set_utc_date(utc(2026, 2, 15, 1, 2, 3));
    REQUIRE(zwo::utc_anchor_for_testing(*rig.driver).has_value());
    REQUIRE(rig.mount.drop_link());
    rig.await_link_lost();
    CHECK_FALSE(zwo::utc_anchor_for_testing(*rig.driver).has_value());
    alpacacore::test::FakeUsbSerialTree tree;
    const zwo::ZwoWifiTarget wifi{"127.0.0.1", rig.mount.port()};
    // The poll leaves its loop and releases the port on its next pass at the latest, so one step is enough.
    CHECK(alpacacore::test::step_until(rig.clock,
                                       [&] { return zwo::enumerate_zwo_mounts(1500, tree.roots(), wifi).size() == 1; },
                                       {.step = 250ms, .limit = 250ms, .rendezvous = 20s}));
}

// ---- Host clock re-sync and motion -------------------------------------------------------------------------------

TEST_CASE("ZWO telescope - a host clock re-sync waits while the mount slews under hand control, and says so once",
          "[zwo][telescope][unit][mutation]") {
    alpacacore::test::HostClockTrustGuard trusted(true);
    std::atomic<int> waits{0};
    alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Info,
                                       [&](alpacacore::logging::LogLevel, std::string_view message) {
                                           if (message.find("the mount clock re-sync waits") != std::string_view::npos)
                                               ++waits;
                                       });
    Rig rig(Options{30.0, -100.0, true});
    rig.connect();
    const int writes = rig.mount.count(":SMTI");
    rig.mount.set_moving(true);
    rig.tick();
    rig.driver->on_host_clock_changed(
        alpacacore::util::HostClockEvent{alpacacore::util::HostClockEvent::Kind::Stepped, 3600000ms});
    REQUIRE(wait_until([&] { return waits.load() == 1; }));  // the re-sync found the mount moving
    // Each step wakes the re-sync's motion wait (it and the poll are parked); it looks again and keeps waiting.
    const auto step = [&] {
        REQUIRE(rig.clock.wait_for_waiters(2, kReal));
        rig.clock.advance(1s);
        REQUIRE(rig.clock.wait_for_woken_settled(kReal));
    };
    for (int i = 0; i < 3; ++i) step();
    CHECK(rig.mount.count(":SMTI") == writes);
    CHECK(waits.load() == 1);
    rig.mount.set_moving(false);
    for (int i = 0; i < 3 && rig.mount.count(":SMTI") == writes; ++i) step();
    CHECK(wait_until([&] { return rig.mount.count(":SMTI") == writes + 1; }));
}

TEST_CASE("ZWO telescope - SiderealTime with no site known is refused", "[zwo][telescope][unit][mutation]") {
    Rig rig(Options{std::nullopt, std::nullopt});
    rig.mount.override_reply(":GMGE", "e1");  // the mount gives no site either
    rig.connect();
    std::string message;
    CHECK(error_code_of([&] { (void)rig.driver->get_sidereal_time(); }, &message) == AlpacaError::InvalidOperation);
    CHECK(message == "SiteLongitude is not available for SiderealTime");
}

TEST_CASE("ZWO telescope - a host clock re-sync does not wait for a parked mount whose status lacks the stopped flag",
          "[zwo][telescope][unit][mutation]") {
    alpacacore::test::HostClockTrustGuard trusted(true);
    Rig rig(Options{30.0, -100.0, true});
    rig.mount.override_reply(":Gps", "", 0);  // this mount answers ":Gps"
    rig.mount.set_park_state(2);
    rig.connect();
    REQUIRE(rig.driver->get_at_park());
    const int writes = rig.mount.count(":SMTI");
    rig.mount.set_moving(true);  // an AM5 can report ":Gps" 2 without the 'N' flag
    rig.tick();
    rig.driver->on_host_clock_changed(
        alpacacore::util::HostClockEvent{alpacacore::util::HostClockEvent::Kind::Stepped, 3600000ms});
    CHECK(wait_until([&] { return rig.mount.count(":SMTI") == writes + 1; }));
    rig.mount.set_moving(false);
}

// open-astro#2072, #2263: a command that ends the RA pulses waits for an RA ":Mg" already past its check.
TEST_CASE("ZWO telescope - AbortSlew waits for an RA guide pulse already on its way out",
          "[zwo][telescope][unit][mutation]") {
    alpacacore::test::Latch held;
    Rig rig;
    zwo::seams_for_testing(*rig.driver).goto_send.set([&](std::string_view label) {
        if (label == ":Mg") held.block();
    });
    rig.connect();
    rig.driver->pulse_guide(2, 100);  // east: the RA axis
    REQUIRE(held.wait_entered());
    auto& abort = rig.call([&] { rig.driver->abort_slew(); });
    CHECK_FALSE(wait_until([&] { return rig.stops() > 0; }, 300ms));
    held.release();
    REQUIRE(abort.wait_for(kReal) == std::future_status::ready);
    abort.get();
    CHECK(rig.stops() == 1);
}

// A Sync the mount refuses as busy (e4) stops it and waits up to 5 x 200 ms for Slewing to end before it tries again.
TEST_CASE("ZWO telescope - a Sync refused as busy waits five 200 ms steps before it tries again",
          "[zwo][telescope][unit][mutation]") {
    Rig rig;
    rig.connect();
    rig.mount.set_moving(true);  // a hand controller slew: Slewing stays true
    rig.tick();
    const double ra = rig.driver->get_right_ascension();
    const double dec = rig.driver->get_declination();
    rig.mount.override_reply(":SMMC", "e4", 1);
    auto& sync = rig.call([&, ra, dec] { rig.driver->sync_to_coordinates(ra, dec); });
    REQUIRE(rig.mount.wait_for_count(":SMMC", 1, kReal));
    int steps = 0;
    while (rig.mount.count(":SMMC") < 2 && steps < 10) {
        REQUIRE(rig.clock.wait_for_waiters(2, kReal));  // the poll and the Sync's wait
        rig.clock.advance(200ms);
        REQUIRE(rig.clock.wait_for_woken_settled(kReal));
        ++steps;
        static_cast<void>(rig.mount.wait_for_count(":SMMC", 2, 50ms));
    }
    CHECK(steps == 5);
    rig.mount.set_moving(false);
    REQUIRE(sync.wait_for(kReal) == std::future_status::ready);
    sync.get();
}

// #3409: a cap stop on the RA axis while the Dec axis jogs leaves the Dec axis's saved Tracking state alone, and the
// Dec stop restores it.
TEST_CASE("ZWO telescope - a cap stop on one axis keeps the other jogging axis's saved Tracking state",
          "[zwo][telescope][unit][mutation]") {
    Rig rig;
    rig.connect();
    rig.start_capped_jog(1);  // saves Tracking (on)
    rig.start_capped_jog(0);  // saves none: the Dec axis holds one
    for (int i = 0; i < 10; ++i) rig.tick(4s);
    rig.start_capped_jog(1);  // Dec renewed: only RA reaches its 60 s cap
    for (int i = 0; i < 4; ++i) rig.tick(4s);
    rig.await_cap_result("the driver stopped it");
    REQUIRE(rig.mount.count(":Qe") == 1);
    rig.mount.set_tracking(false);  // the mount dropped tracking during the jogs
    rig.tick();
    const int enables = rig.mount.count(":Te");
    rig.driver->move_axis(1, 0.0);
    CHECK(rig.mount.count(":Te") == enables + 1);
}

TEST_CASE("ZWO telescope - a jog whose rate write fails lets the telemetry poll run again",
          "[zwo][telescope][unit][mutation]") {
    Rig rig;
    zwo::seams_for_testing(*rig.driver).goto_send.set([](std::string_view label) {
        if (label == ":Rv") throw AlpacaException("the rate write failed", AlpacaError::DriverException);
    });
    rig.connect();
    CHECK(error_code_of([&] { rig.driver->move_axis(0, 1.0); }) == AlpacaError::DriverException);
    const int polls = rig.mount.count(":GU");
    rig.tick();
    rig.tick();
    CHECK(rig.mount.count(":GU") > polls);
}

TEST_CASE("ZWO telescope - a guide pulse whose drain is refused after the link dropped is NotConnected",
          "[zwo][telescope][unit][mutation]") {
    Rig rig;
    alpacacore::test::CaseWatchdog watchdog(30s);
    std::future<void> loser;  // finds the dropped link while the drain start is in progress
    zwo::seams_for_testing(*rig.driver).pulse_spawn.set([&](std::function<void()>) -> std::thread {
        REQUIRE(rig.mount.drop_link());
        loser = std::async(std::launch::async, [driver = rig.driver.get()] {
            static_cast<void>(error_code_of([&] { (void)driver->command_string(":GU#", false); }));
            static_cast<void>(driver->get_link_fault());  // publishes the loss (it then waits for this start)
        });
        CHECK(wait_until([&] { return !rig.driver->get_connected(); }));
        throw AlpacaException("no thread for the drain", AlpacaError::DriverException);
    });
    rig.connect();
    CHECK(error_code_of([&] { rig.driver->pulse_guide(0, 100); }) == AlpacaError::NotConnected);
    REQUIRE(loser.valid());
    REQUIRE(loser.wait_for(kReal) == std::future_status::ready);
    loser.get();
}

// The driver's own 0.10-0.90x check allows 1e-9 of rounding at each end; a rate that lands exactly on the allowance is
// taken (and clamped).
TEST_CASE("ZWO telescope - a guide rate exactly at the rounding allowance of 0.10x or 0.90x is accepted",
          "[zwo][telescope][unit][mutation]") {
    Rig rig;
    constexpr double kLowest = 0.00041780745820093116;  // (0.10 - 1e-9) x sidereal, exactly
    constexpr double kHighest = 0.003760267165589126;   // (0.90 + 1e-9) x sidereal, exactly
    CHECK(error_code_of([&] { rig.driver->set_guide_rate({kLowest, kLowest}); }) == 0);
    CHECK(error_code_of([&] { rig.driver->set_guide_rate({kHighest, kHighest}); }) == 0);
}

TEST_CASE("ZWO telescope - after Unpark succeeds or fails the poll can detect a parked mount",
          "[zwo][telescope][unit][mutation]") {
    Rig rig;
    rig.mount.override_reply(":Gps", "", 0);  // this mount answers ":Gps"
    rig.connect();
    SECTION("success") { rig.driver->unpark(); }
    SECTION("failure") {
        rig.mount.override_reply(":Spu", "e2", 1);
        CHECK(error_code_of([&] { rig.driver->unpark(); }) == AlpacaError::InvalidValue);
    }
    rig.mount.set_park_state(2);
    rig.tick();
    CHECK(rig.driver->get_at_park());
}

TEST_CASE("ZWO telescope - Tracking on and FindHome while parked are refused as parked",
          "[zwo][telescope][unit][mutation]") {
    Rig rig;
    rig.mount.override_reply(":Gps", "", 0);  // this mount answers ":Gps"
    rig.mount.set_park_state(2);
    rig.connect();
    REQUIRE(rig.driver->get_at_park());
    CHECK(error_code_of([&] { rig.driver->set_tracking(true); }) == AlpacaError::InvalidWhileParked);
    CHECK(error_code_of([&] { rig.driver->find_home(); }) == AlpacaError::InvalidWhileParked);
    CHECK(rig.mount.count(":Te") == 0);
    CHECK(rig.mount.count(":hC") == 0);
}

TEST_CASE("ZWO telescope - a GOTO whose site write fails is kept as a slew failure",
          "[zwo][telescope][unit][mutation]") {
    Rig rig;
    rig.connect();
    rig.mount.override_reply(":SMGE", "e2", 1);
    rig.driver->slew_to_coordinates_async(12.0, 40.0);
    std::string message;
    CHECK(wait_until([&] {
        return error_code_of([&] { (void)rig.driver->get_slewing(); }, &message) == AlpacaError::DriverException;
    }));
    CHECK(message.find("SlewToTargetAsync failed: :SMGE failed with mount error e2") != std::string::npos);
    CHECK(rig.mount.count(":MS") == 0);
}

TEST_CASE("ZWO telescope - a reconnect after a link lost mid-pulse starts with no pulse window",
          "[zwo][telescope][unit][mutation]") {
    Rig rig;
    rig.connect();
    rig.driver->pulse_guide(0, 3000);
    REQUIRE(rig.mount.wait_for_count(":Mg", 1, kReal));
    REQUIRE(rig.driver->get_is_pulse_guiding());
    REQUIRE(rig.mount.drop_link());
    static_cast<void>(
        error_code_of([&] { (void)rig.driver->command_string(":GU#", false); }));  // meets the dropped link
    static_cast<void>(rig.driver->get_link_fault());                               // publishes the loss
    REQUIRE_FALSE(rig.driver->get_connected());
    rig.driver->set_connected(true);
    REQUIRE(rig.driver->get_connected());
    CHECK_FALSE(rig.driver->get_is_pulse_guiding());
}

TEST_CASE("ZWO telescope - the connect's time sync writes the host time when no site is known",
          "[zwo][telescope][unit][mutation]") {
    alpacacore::test::HostClockTrustGuard trusted(true);
    Rig rig(Options{std::nullopt, std::nullopt, true});
    rig.mount.override_reply(":GMGE", "e1");  // no site from the mount either
    rig.connect();
    CHECK(rig.mount.count(":SMGE") == 0);
    CHECK(rig.mount.count(":SMTI") == 1);
}

TEST_CASE("ZWO telescope - a redundant Connected write with no site known sends no time while a jog runs",
          "[zwo][telescope][unit][mutation]") {
    alpacacore::test::HostClockTrustGuard trusted(true);
    Rig rig(Options{std::nullopt, std::nullopt, true});
    rig.mount.override_reply(":GMGE", "e1");  // no site: the time write is the refresh's first write
    rig.connect();
    rig.driver->move_axis(0, 1.0);
    const int times = rig.mount.count(":SMTI");
    rig.driver->set_connected(true);
    CHECK(rig.mount.count(":SMTI") == times);
    rig.driver->abort_slew();
}
