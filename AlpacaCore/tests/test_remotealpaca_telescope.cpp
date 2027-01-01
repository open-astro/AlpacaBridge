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

// The remotealpaca Telescope proxied device (decision 0023, issue #1753 slice 5, #2710) over the scripted
// FakeHttpClient and a scripted upstream (alpaca_upstream_script.h), with the poll and the MoveAxis cap on the fake
// task clock (decision 0005). Fake evidence only: no socket, no network, no mount. Cases 3 and 4 (and part of 6) of the
// required set come from the driver's contract_sweep.h entry, and the sweep's tier-2 host runs the telescope cases
// (Park and MoveAxis return at once, InvalidValue while parked, the target flags). The rules the Telescope shares with
// the other proxied devices live in UpstreamProxy (upstream_proxy.h) and are covered by
// test_remotealpaca_observingconditions.cpp; the cases here pin what the Telescope's own members do with each of them.
// The [goto-safety] cases are the motion guards that fit a proxy: the MoveAxis cap and the relink stop.

#include <alpacacore/alpaca_errors.h>
#include <alpacacore/telescope_driver.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/http_client.h>
#include <alpacacore/util/link_health.h>
#include <alpacacore/util/motion_guards.h>
#include <alpacacore/util/motion_policy.h>
#include <alpacacore/vendor/remotealpaca/remote_alpaca_client.h>
#include <alpacacore/vendor/remotealpaca/remotealpaca_telescope_driver.h>
#include <alpacacore/vendor/remotealpaca/self_loop.h>
#include <alpacacore/version.h>

#ifdef ALPACACORE_ENABLE_SYNSCAN
#include <alpacacore/vendor/synscan/synscan_telescope_driver.h>
#endif

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <cstdio>
#include <functional>
#include <limits>
#include <memory>
#include <mutex>
#include <string>
#include <string_view>
#include <system_error>
#include <thread>
#include <tuple>
#include <typeinfo>
#include <utility>
#include <variant>
#include <vector>

#include "alpaca_upstream_script.h"
#include "catch2_compat.h"
#include "driver_rig.h"
#include "fake_http_client.h"
#include "fake_task_clock.h"

namespace {

namespace AlpacaError = alpacacore::AlpacaError;
namespace remote = alpacacore::vendor::remotealpaca;
using alpacacore::TelescopeDriver;
using alpacacore::test::alpaca_error_message;
using alpacacore::test::AlpacaUpstreamScript;
using alpacacore::test::error_code_of;
using alpacacore::test::require_alpaca_error;

constexpr std::chrono::milliseconds kRendezvous{5000};
constexpr int kUpstreamPort = 11111;
const std::string kPrefix = "127.0.0.1:11111: ";

// The fake clock, the scripted upstream behind the fake HTTP client, and the driver, destroyed in reverse.
struct Rig {
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeHttpClient http;
    AlpacaUpstreamScript upstream{AlpacaUpstreamScript::Kind::Telescope};
    std::unique_ptr<TelescopeDriver> driver;

    explicit Rig(std::chrono::seconds poll = std::chrono::seconds(1), remote::ServerAddressSource self = {},
                 int device_number = 0) {
        upstream.install(http);
        // poll() then also waits for a MoveAxis cap body that has not reached the clock yet, so a loaded host cannot
        // run the cap's 60 s out before its thread starts.
        clock.set_track_task_starts(true);
        driver =
            remote::create_remotealpaca_telescope(device_number, config(poll), http.client(), std::move(self), clock);
    }
    Rig(const Rig&) = delete;
    Rig& operator=(const Rig&) = delete;
    ~Rig() { driver.reset(); }

    static remote::RemoteDeviceConfig config(std::chrono::seconds poll) {
        remote::RemoteDeviceConfig config;
        config.host = "127.0.0.1";
        config.port = kUpstreamPort;
        config.upstream_device_number = 0;
        config.poll_period = poll;
        return config;
    }

    // Connect, then wait for the poll to park on the clock.
    void connect() {
        REQUIRE(alpacacore::test::connect_and_park(*driver, clock, kRendezvous));
        REQUIRE(driver->get_connected());
    }

    // One poll period on the clock; returns when the woken poll (and a MoveAxis cap) has parked again or ended.
    void poll(std::chrono::nanoseconds by = std::chrono::seconds(1)) {
        clock.advance(by);
        REQUIRE(clock.wait_for_woken_settled(kRendezvous));
    }

    // Three failed polls in a row latch the fault (decision 0009 rule 1); the upstream answers again after them.
    void fault() {
        http.fail_next(3);
        poll();
        poll();
        poll();
        REQUIRE(driver->get_connected());
        REQUIRE_FALSE(driver->get_link_fault().empty());
    }

    // A refused poll is a lost link at once (decision 0009 point 2(a)).
    void lose() {
        http.refuse_next(1);
        poll();
        REQUIRE_FALSE(driver->get_connected());
    }

    // The PUT members the upstream took from `from` on.
    std::vector<std::string> puts_from(std::size_t from) const {
        const auto all = upstream.puts();
        return {all.begin() + static_cast<std::ptrdiff_t>(std::min(from, all.size())), all.end()};
    }
};

double nan() { return std::numeric_limits<double>::quiet_NaN(); }

// Runs the MoveAxis cap of a move sent now to its 60 s deadline: one poll period at a time, so the frame never ages.
void run_to_cap(Rig& rig) {
    for (int s = 0; s < static_cast<int>(alpacacore::util::kMaxMoveAxisDuration.count()); ++s) rig.poll();
}

// Steps the verified stop's 250 ms polls until Slewing raises (the cap kept its outcome), at most `steps` of them.
int stop_steps_until_raised(Rig& rig, int steps) {
    for (int i = 0; i < steps; ++i) {
        if (error_code_of([&] { (void)rig.driver->get_slewing(); }) != 0) return i;
        rig.poll(alpacacore::util::kStopVerifyPollInterval);
    }
    return -1;
}

}  // namespace

TEST_CASE("Remote Alpaca Telescope Driver - Defaults", "[remotealpaca][telescope][unit]") {
    Rig rig;
    REQUIRE(rig.driver->get_device_type() == alpacacore::DeviceType::Telescope);
    REQUIRE(rig.driver->get_device_number() == 0);
    REQUIRE_FALSE(rig.driver->get_connected());
    CHECK_FALSE(rig.driver->get_connecting());
    CHECK(rig.driver->get_name() == "Remote Alpaca Telescope");
    CHECK(rig.driver->get_link_fault().empty());
    CHECK(rig.driver->get_device_state().empty());
    // The capabilities answer while disconnected: false before any Connect has read the upstream's. CanSlew and
    // CanSlewAltAz are always false: the synchronous slews are not proxied.
    CHECK_FALSE(rig.driver->get_can_park());
    CHECK_FALSE(rig.driver->get_can_slew_async());
    CHECK_FALSE(rig.driver->get_can_pulse_guide());
    CHECK_FALSE(rig.driver->get_can_slew());
    CHECK_FALSE(rig.driver->get_can_slew_alt_az());
    for (int axis = 0; axis < 3; ++axis) CHECK_FALSE(rig.driver->get_can_move_axis(axis));
    require_alpaca_error([&] { (void)rig.driver->get_tracking_rates(); }, AlpacaError::NotConnected);
    CHECK(rig.http.calls() == 0);  // building the driver touches no network
}

TEST_CASE("Remote Alpaca Telescope Driver - Device metadata", "[remotealpaca][telescope][unit]") {
    Rig rig(std::chrono::seconds(1), {}, 3);
    CHECK(rig.driver->get_device_number() == 3);
    CHECK(rig.driver->get_description() == "Remote Telescope on 127.0.0.1:11111 device 0");
    CHECK(rig.driver->get_driver_info() == "AlpacaCore Remote Alpaca Telescope Driver");
    CHECK(rig.driver->get_driver_version() == alpacacore::kVersion);
    CHECK(rig.driver->get_interface_version() == 4);
    CHECK(rig.driver->get_unique_id() == "REMOTEALPACA_TEL_3");
    // Decision 0023 rule 5: the UniqueID is this server's own, never the upstream's, connected or not.
    rig.upstream.set("uniqueid", "\"upstream-unique-id-0000\"");
    rig.connect();
    CHECK(rig.driver->get_unique_id() == "REMOTEALPACA_TEL_3");
    CHECK(rig.upstream.calls("uniqueid") == 0);
    CHECK(rig.driver->get_name() == "Remote Alpaca Alpaca Simulator Telescope");
    CHECK(rig.driver->get_description() == "ASCOM Alpaca Simulator Telescope");
}

TEST_CASE("Remote Alpaca Telescope Driver - the getters serve the snapshot and the Connect's reads, calling nothing",
          "[remotealpaca][telescope][unit]") {
    Rig rig;
    rig.connect();
    auto& t = *rig.driver;
    const int calls_after_connect = rig.http.calls();
    // The frame.
    CHECK(t.get_right_ascension() == 6.0);
    CHECK(t.get_declination() == 30.0);
    CHECK(t.get_altitude() == 45.0);
    CHECK(t.get_azimuth() == 90.0);
    CHECK(t.get_tracking());
    CHECK_FALSE(t.get_slewing());
    CHECK_FALSE(t.get_at_park());
    CHECK_FALSE(t.get_at_home());
    CHECK(t.get_side_of_pier() == 0);
    CHECK_FALSE(t.get_is_pulse_guiding());
    // What the Connect read.
    CHECK(t.get_can_park());
    CHECK(t.get_can_slew_async());
    CHECK(t.get_can_move_axis(0));
    CHECK(t.get_can_move_axis(1));
    CHECK_FALSE(t.get_can_move_axis(2));
    const auto rates = t.get_axis_rate_ranges(0);
    REQUIRE(rates.size() == 1);
    CHECK(rates[0].first == 0.0);
    CHECK(rates[0].second == 4.0);
    CHECK(t.get_axis_rate_ranges(2).empty());
    CHECK(t.get_alignment_mode() == alpacacore::AlignmentMode::GermanPolar);
    CHECK(t.get_equatorial_system() == alpacacore::EquatorialSystem::Topocentric);
    CHECK(t.get_aperture_diameter() == 0.2);
    CHECK(t.get_focal_length() == 1.2);
    CHECK(t.get_site_latitude() == 51.5);
    CHECK(t.get_site_longitude() == -0.1);
    CHECK(t.get_site_elevation() == 35.0);
    CHECK(t.get_tracking_rates() == std::vector<int>{0, 1, 2, 3});
    CHECK(t.get_tracking_rate() == 0);
    CHECK(t.get_guide_rate().ra == 0.004178);
    CHECK_FALSE(t.get_does_refraction());
    CHECK(t.get_slew_settle_time() == 0);
    CHECK(rig.http.calls() == calls_after_connect);

    // The poll measures the frame only: twelve GETs, none of the Connect's reads.
    const int canpark = rig.upstream.calls("canpark");
    rig.upstream.set("rightascension", "7.25");
    rig.upstream.set("sitelatitude", "10");
    CHECK(t.get_right_ascension() == 6.0);  // until the next poll the frame holds
    const int before = rig.http.calls();
    rig.poll();
    CHECK(rig.http.calls() - before == 12);
    CHECK(t.get_right_ascension() == 7.25);
    CHECK(t.get_site_latitude() == 51.5);
    CHECK(rig.upstream.calls("canpark") == canpark);
}

// The clocks are served advanced by the frame's age; DeviceState's TimeStamp is when the frame was measured.
TEST_CASE("Remote Alpaca Telescope Driver - UTCDate and SiderealTime advance with the frame's age",
          "[remotealpaca][telescope][unit]") {
    Rig rig;
    rig.connect();
    auto& t = *rig.driver;
    const auto upstream_utc = alpacacore::test::parse_timestamp("2026-11-26T12:00:00.000Z");
    CHECK(t.get_utc_date() == upstream_utc);
    CHECK(t.get_sidereal_time() == 12.5);
    remote::set_poll_paused_for_testing(t, true);
    rig.poll(std::chrono::seconds(20));
    CHECK(t.get_utc_date() == upstream_utc + std::chrono::seconds(20));
    CHECK(std::abs(t.get_sidereal_time() - (12.5 + 20.0 * 1.00273790935 / 3600.0)) < 1e-9);
    const auto stamp = alpacacore::test::parse_timestamp(alpacacore::test::time_stamp_of(t));
    const auto age = std::chrono::system_clock::now() - stamp;
    CHECK(age >= std::chrono::seconds(19));
    CHECK(age <= std::chrono::seconds(25));
    // A UTCDate write is forwarded and written through: it reads back at once, still advancing with the age.
    const auto written = alpacacore::test::parse_timestamp("2026-12-01T00:00:00.000Z");
    t.set_utc_date(written);
    CHECK(rig.upstream.calls("utcdate") >= 1);
    CHECK(t.get_utc_date() == written);
    remote::set_poll_paused_for_testing(t, false);
    // An upstream UTCDate that is not ISO 8601 is the upstream's failure, not a lost poll.
    rig.upstream.set("utcdate", "\"yesterday\"");
    rig.poll();
    require_alpaca_error([&] { (void)t.get_utc_date(); }, AlpacaError::DriverException);
    CHECK(t.get_link_fault().empty());
    // Nor is a date the calendar does not have.
    rig.upstream.set("utcdate", "\"2026-02-31T12:00:00.000Z\"");
    rig.poll();
    require_alpaca_error([&] { (void)t.get_utc_date(); }, AlpacaError::DriverException);
    rig.upstream.set("utcdate", "\"2028-02-29T12:00:00Z\"");
    rig.poll();
    CHECK(t.get_utc_date() == alpacacore::test::parse_timestamp("2028-02-29T12:00:00.000Z"));
}

// Decision 0014: a UTCDate write is anchored on the task clock when it is written (util::UtcOffset), so it reads back
// advanced by exactly the task-clock time since, whatever the frame's age was at the write; a poll then serves the
// upstream's own clock again, anchored where it was read.
TEST_CASE("Remote Alpaca Telescope Driver - a UTCDate write reads back advanced by task-clock time",
          "[remotealpaca][telescope][unit]") {
    Rig rig;
    rig.connect();
    auto& t = *rig.driver;
    remote::set_poll_paused_for_testing(t, true);
    rig.poll(std::chrono::seconds(15));  // the frame is 15 s old when the write lands (the loss bound is 30 s)
    const auto written = alpacacore::test::parse_timestamp("2027-01-15T08:00:00.000Z");
    t.set_utc_date(written);
    CHECK(t.get_utc_date() == written);
    rig.poll(std::chrono::seconds(7));
    CHECK(t.get_utc_date() == written + std::chrono::seconds(7));
    rig.clock.advance(std::chrono::milliseconds(250));
    CHECK(t.get_utc_date() == written + std::chrono::milliseconds(7250));
    // The next poll serves the upstream's clock, which took the write: its value, anchored where it was read.
    remote::set_poll_paused_for_testing(t, false);
    rig.poll();
    CHECK(t.get_utc_date() == written);  // the scripted upstream's clock does not run
    remote::set_poll_paused_for_testing(t, true);
    rig.poll(std::chrono::seconds(2));
    CHECK(t.get_utc_date() == written + std::chrono::seconds(2));
    remote::set_poll_paused_for_testing(t, false);
}

// Falsified by: remotealpaca_telescope_driver.cpp:186 `day < 1` becomes `<=` (also `hour < 0` becomes `<=`,
// `hour > 23`, `minute > 59` and `second > 60` become `>=`): the first day, hour 00, hour 23, minute 59 or the leap
// second is refused; also :201 `text[at] == 'z'` becomes `!=` (a lowercase z is refused and a trailing x is taken).
TEST_CASE("Remote Alpaca Telescope Driver - an upstream UTCDate at the edges of the day parses",
          "[remotealpaca][telescope][unit]") {
    Rig rig;
    rig.connect();
    auto& t = *rig.driver;
    const auto upstream_utc = [&](const std::string& text) {
        rig.upstream.set("utcdate", "\"" + text + "\"");
        rig.poll();
        return t.get_utc_date();
    };
    CHECK(upstream_utc("2026-12-01T00:00:00Z") == alpacacore::test::parse_timestamp("2026-12-01T00:00:00.000Z"));
    // The leap second is the first second of the next minute.
    CHECK(upstream_utc("2026-12-31T23:59:60Z") == alpacacore::test::parse_timestamp("2027-01-01T00:00:00.000Z"));
    CHECK(upstream_utc("2026-11-26T12:00:00z") == alpacacore::test::parse_timestamp("2026-11-26T12:00:00.000Z"));
    rig.upstream.set("utcdate", "\"2026-11-26T12:00:00x\"");
    rig.poll();
    require_alpaca_error([&] { (void)t.get_utc_date(); }, AlpacaError::DriverException);
}

// Falsified by: remotealpaca_telescope_driver.cpp:197 `digit * scale` becomes `/` (also :195 the first scale
// initialised to 100000001, :198 `scale /= 10` becomes `*=`, and the text.size() calls at :194, :196 and :201 replaced
// with 42): a fraction reads wrong, or a long text with a fraction is refused.
TEST_CASE("Remote Alpaca Telescope Driver - an upstream UTCDate keeps its fraction of a second",
          "[remotealpaca][telescope][unit]") {
    Rig rig;
    rig.connect();
    auto& t = *rig.driver;
    const auto upstream_utc = [&](const std::string& text) {
        rig.upstream.set("utcdate", "\"" + text + "\"");
        rig.poll();
        return t.get_utc_date();
    };
    const auto base = alpacacore::test::parse_timestamp("2026-11-26T12:00:00.000Z");
    CHECK(upstream_utc("2026-11-26T12:00:00.5Z") == base + std::chrono::milliseconds(500));
    CHECK(upstream_utc("2026-11-26T12:00:00.25Z") == base + std::chrono::milliseconds(250));
    // sscanf skips leading blanks, so the fraction starts past index 42.
    CHECK(upstream_utc(std::string(25, ' ') + "2026-11-26T12:00:00.5Z") == base + std::chrono::milliseconds(500));
    // Digits past the nanosecond add nothing; the Z sits at index 45.
    CHECK(upstream_utc("2026-11-26T12:00:00.1234567890123456789012345Z") ==
          base + std::chrono::duration_cast<std::chrono::system_clock::duration>(std::chrono::nanoseconds(123456789)));
}

// Falsified by: remotealpaca_telescope_driver.cpp:202 `year < 1678 || year > 2261` removed: an upstream UTCDate in
// 1600 reads back as 2184 and one in 2300 as 1715 (int64 nanoseconds overflow, #3215).
TEST_CASE("Remote Alpaca Telescope Driver - an upstream UTCDate in a year the system clock cannot hold is refused",
          "[remotealpaca][telescope][unit]") {
    Rig rig;
    rig.connect();
    auto& t = *rig.driver;
    const auto upstream_utc = [&](const std::string& text) {
        rig.upstream.set("utcdate", "\"" + text + "\"");
        rig.poll();
        return t.get_utc_date();
    };
    using namespace std::chrono;
    // The first and last accepted years, each at its very edge.
    CHECK(upstream_utc("1678-01-01T00:00:00Z") ==
          time_point_cast<system_clock::duration>(sys_days{year{1678} / 1 / 1}));
    CHECK(upstream_utc("2261-12-31T23:59:59Z") ==
          time_point_cast<system_clock::duration>(sys_days{year{2261} / 12 / 31} + hours{23} + minutes{59} +
                                                  seconds{59}));
    for (const char* bad : {"1677-12-31T23:59:59Z", "2262-01-01T00:00:00Z", "1600-01-01T00:00:00Z",
                            "2300-01-01T00:00:00Z", "0050-01-01T00:00:00Z", "9999-12-31T23:59:59Z"}) {
        INFO(bad);
        rig.upstream.set("utcdate", std::string("\"") + bad + "\"");
        rig.poll();
        require_alpaca_error([&] { (void)t.get_utc_date(); }, AlpacaError::DriverException);
        CHECK(t.get_link_fault().empty());
    }
}

// Falsified by: remotealpaca_telescope_driver.cpp:248 `proxy_.link_lost()` in get_connected() reads false (a loss a
// getter latched while the poll is paused reads Connected true until on_lost() runs).
TEST_CASE("Remote Alpaca Telescope Driver - a loss a getter latches reads Connected false at once",
          "[remotealpaca][telescope][unit]") {
    Rig rig;
    rig.connect();
    auto& t = *rig.driver;
    remote::set_poll_paused_for_testing(t, true);  // no cycle(), so no on_lost() clears the connected flag
    rig.poll(std::chrono::seconds(31));
    require_alpaca_error([&] { (void)t.get_right_ascension(); }, AlpacaError::NotConnected);
    CHECK_FALSE(t.get_connected());
    remote::set_poll_paused_for_testing(t, false);
}

// Falsified by: remotealpaca_telescope_driver.cpp:263 `consume_pending_disconnect(...)` replaced with true (the queued
// Connect forwards a Connect upstream, and the deferred Disconnect then forwards a second Disconnect).
TEST_CASE("Remote Alpaca Telescope Driver - a Connect cancelled while it waits for a Disconnect sends nothing upstream",
          "[remotealpaca][telescope][unit]") {
    alpacacore::test::Latch disconnect_put;
    std::atomic<bool> hold{true};
    Rig rig;
    rig.connect();
    rig.http.set_responder([&](const alpacacore::test::FakeHttpClient::Request& request) {
        if (request.method == "PUT" && request.url.find("/disconnect") != std::string::npos && hold.exchange(false)) {
            disconnect_put.block();
        }
        return rig.upstream.answer(request);
    });
    const int connects = rig.upstream.calls("connect");
    const int disconnects = rig.upstream.calls("disconnect");
    // The sync Disconnect holds the transition lock while its PUT waits; the Connect task queues behind it, and a
    // Disconnect is recorded against that Connect.
    std::thread sync_disconnect([&] { rig.driver->set_connected(false); });
    const bool entered = disconnect_put.wait_entered();
    if (entered) {
        rig.driver->connect();
        rig.driver->disconnect();
    }
    disconnect_put.release();
    sync_disconnect.join();
    REQUIRE(entered);
    REQUIRE(alpacacore::test::wait_until([&] { return !rig.driver->get_connecting(); }, kRendezvous));
    CHECK_FALSE(rig.driver->get_connected());
    CHECK(rig.upstream.calls("connect") == connects);
    CHECK(rig.upstream.calls("disconnect") == disconnects + 1);
}

// Falsified by: remotealpaca_telescope_driver.cpp:294 `can(&Settings::can_find_home)` replaced with true or false
// (also :296 can_pulse_guide replaced with false, :297 can_set_declination_rate replaced with true or false).
TEST_CASE(
    "Remote Alpaca Telescope Driver - CanFindHome and CanPulseGuide and CanSetDeclinationRate follow the upstream",
    "[remotealpaca][telescope][unit]") {
    {
        Rig rig;
        CHECK_FALSE(rig.driver->get_can_find_home());
        CHECK_FALSE(rig.driver->get_can_set_declination_rate());
        rig.connect();
        CHECK(rig.driver->get_can_find_home());
        CHECK(rig.driver->get_can_pulse_guide());
        CHECK(rig.driver->get_can_set_declination_rate());
    }
    Rig rig;
    for (const char* can : {"canfindhome", "canpulseguide", "cansetdeclinationrate"}) rig.upstream.set(can, "false");
    rig.connect();
    CHECK_FALSE(rig.driver->get_can_find_home());
    CHECK_FALSE(rig.driver->get_can_pulse_guide());
    CHECK_FALSE(rig.driver->get_can_set_declination_rate());
}

// Falsified by: remotealpaca_telescope_driver.cpp:298-307 `can(&Settings::can_set_guide_rates)`, can_set_park,
// can_set_pier_side, can_set_right_ascension_rate, can_set_tracking, can_slew_alt_az_async, can_sync, can_sync_alt_az
// or can_unpark replaced with true or false.
TEST_CASE("Remote Alpaca Telescope Driver - the remaining Can getters follow the upstream",
          "[remotealpaca][telescope][unit]") {
    using Getter = bool (TelescopeDriver::*)() const;
    const std::vector<std::pair<const char*, Getter>> caps{
        {"cansetguiderates", &TelescopeDriver::get_can_set_guide_rates},
        {"cansetpark", &TelescopeDriver::get_can_set_park},
        {"cansetpierside", &TelescopeDriver::get_can_set_pier_side},
        {"cansetrightascensionrate", &TelescopeDriver::get_can_set_right_ascension_rate},
        {"cansettracking", &TelescopeDriver::get_can_set_tracking},
        {"canslewaltazasync", &TelescopeDriver::get_can_slew_alt_az_async},
        {"cansync", &TelescopeDriver::get_can_sync},
        {"cansyncaltaz", &TelescopeDriver::get_can_sync_alt_az},
        {"canunpark", &TelescopeDriver::get_can_unpark},
    };
    {
        Rig rig;
        for (const auto& [member, get] : caps) CHECK_FALSE((*rig.driver.*get)());
        rig.connect();
        for (const auto& [member, get] : caps) {
            INFO(member);
            CHECK((*rig.driver.*get)());
        }
    }
    Rig rig;
    for (const auto& [member, get] : caps) rig.upstream.set(member, "false");
    rig.connect();
    for (const auto& [member, get] : caps) {
        INFO(member);
        CHECK_FALSE((*rig.driver.*get)());
    }
}

// Falsified by: remotealpaca_telescope_driver.cpp:316 `proxy_.connected()` replaced with false (the upstream's
// CanMoveAxis error then reads false).
TEST_CASE("Remote Alpaca Telescope Driver - a CanMoveAxis the upstream refuses throws its error while connected",
          "[remotealpaca][telescope][unit]") {
    Rig rig;
    rig.upstream.set_error_for("canmoveaxis", "2", 0x400, "no third axis");
    rig.connect();
    require_alpaca_error([&] { (void)rig.driver->get_can_move_axis(2); }, AlpacaError::NotImplemented);
    CHECK(rig.driver->get_can_move_axis(0));
}

// Falsified by: remotealpaca_telescope_driver.cpp:316 `answer.value.value_or(false)` replaced with false.
TEST_CASE("Remote Alpaca Telescope Driver - CanMoveAxis after a Disconnect keeps the last Connect's answers",
          "[remotealpaca][telescope][unit]") {
    Rig rig;
    rig.connect();
    rig.driver->set_connected(false);
    CHECK(rig.driver->get_can_move_axis(0));
    CHECK(rig.driver->get_can_move_axis(1));
    CHECK_FALSE(rig.driver->get_can_move_axis(2));
}

// Falsified by: remotealpaca_telescope_driver.cpp:335 `mode < 0` or :344 `system < 0` replaced with `<=`, :344
// `system > 4` replaced with `>=`, or :353 `s.aperture_area.get()` replaced with 0 or 42.
TEST_CASE(
    "Remote Alpaca Telescope Driver - the lowest and highest AlignmentMode and EquatorialSystem and the "
    "ApertureArea are served",
    "[remotealpaca][telescope][unit]") {
    {
        Rig rig;
        rig.upstream.set("alignmentmode", "0");
        rig.upstream.set("equatorialsystem", "0");
        rig.connect();
        CHECK(rig.driver->get_alignment_mode() == alpacacore::AlignmentMode::AltAz);
        CHECK(rig.driver->get_equatorial_system() == alpacacore::EquatorialSystem::Other);
        CHECK(rig.driver->get_aperture_area() == 0.0269);
    }
    Rig rig;
    rig.upstream.set("equatorialsystem", "4");
    rig.connect();
    CHECK(rig.driver->get_equatorial_system() == alpacacore::EquatorialSystem::B1950);
}

// Falsified by: remotealpaca_telescope_driver.cpp:385 `seconds < 0` replaced with `<=`, or :417 `meters < -300.0`
// replaced with `<=` or `meters > 10000.0` replaced with `>=`.
TEST_CASE("Remote Alpaca Telescope Driver - SiteElevation and SlewSettleTime take the ends of their ranges",
          "[remotealpaca][telescope][unit]") {
    Rig rig;
    rig.connect();
    auto& t = *rig.driver;
    t.set_site_elevation(-300.0);
    CHECK(t.get_site_elevation() == -300.0);
    t.set_site_elevation(10000.0);
    CHECK(t.get_site_elevation() == 10000.0);
    t.set_slew_settle_time(5);  // the script serves 0 already
    t.set_slew_settle_time(0);
    CHECK(t.get_slew_settle_time() == 0);
}

// Falsified by: remotealpaca_telescope_driver.cpp:408 `util::validate_longitude(degrees)` removed, :417
// `std::isfinite(meters)` replaced with true, or :463 the Declination `check_guide_rate_arguments` removed.
TEST_CASE(
    "Remote Alpaca Telescope Driver - a bad SiteLongitude or SiteElevation or Declination guide rate is "
    "InvalidValue before NotConnected",
    "[remotealpaca][telescope][unit]") {
    Rig rig;
    auto& t = *rig.driver;
    require_alpaca_error([&] { t.set_site_longitude(181.0); }, AlpacaError::InvalidValue);
    require_alpaca_error([&] { t.set_site_elevation(nan()); }, AlpacaError::InvalidValue);
    require_alpaca_error([&] { t.set_guide_rate({0.003, -0.1}); }, AlpacaError::InvalidValue);
    CHECK(rig.http.calls() == 0);
}

// Falsified by: remotealpaca_telescope_driver.cpp:388 `proxy_.require_connected()` or :464 `require_frame()` removed
// (disconnected: the PUT goes out), or :464, :552 or :575 `require_frame()` removed (faulted: the PUT goes out).
TEST_CASE(
    "Remote Alpaca Telescope Driver - SlewSettleTime and GuideRate and UTCDate and SideOfPier writes send "
    "nothing while disconnected or faulted",
    "[remotealpaca][telescope][unit]") {
    Rig rig;
    auto& t = *rig.driver;
    require_alpaca_error([&] { t.set_slew_settle_time(3); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { t.set_guide_rate({0.003, 0.002}); }, AlpacaError::NotConnected);
    CHECK(rig.http.calls() == 0);
    rig.connect();
    rig.fault();
    const std::size_t from = rig.upstream.puts().size();
    require_alpaca_error([&] { t.set_guide_rate({0.003, 0.002}); }, AlpacaError::DriverException);
    require_alpaca_error([&] { t.set_utc_date(alpacacore::test::parse_timestamp("2027-01-01T00:00:00.000Z")); },
                         AlpacaError::DriverException);
    require_alpaca_error([&] { t.set_side_of_pier(1); }, AlpacaError::DriverException);
    CHECK(rig.puts_from(from).empty());
}

// Falsified by: remotealpaca_telescope_driver.cpp:853 `proxy_.connected()` replaced with false (the upstream's CanPark
// error then reads false) or `answer.value.value_or(false)` replaced with false, or :854 `answer.get()` replaced with
// true.
TEST_CASE(
    "Remote Alpaca Telescope Driver - a Can getter throws the upstream's error while connected and keeps its answer "
    "after a Disconnect",
    "[remotealpaca][telescope][unit]") {
    Rig rig;
    rig.upstream.set_error("canpark", 0x400, "CanPark is not implemented");
    rig.upstream.set("cansync", "false");
    rig.connect();
    auto& t = *rig.driver;
    require_alpaca_error([&] { (void)t.get_can_park(); }, AlpacaError::NotImplemented);
    CHECK_FALSE(t.get_can_sync());
    CHECK(t.get_can_slew_async());
    t.set_connected(false);
    CHECK_FALSE(t.get_can_park());
    CHECK_FALSE(t.get_can_sync());
    CHECK(t.get_can_slew_async());
}

// Falsified by: remotealpaca_telescope_driver.cpp:688, :697, :729, :737, :745, :769 or :790 `require_frame()` removed
// (faulted: the PUT goes out).
TEST_CASE(
    "Remote Alpaca Telescope Driver - the other slews and Unpark and SetPark and syncs send nothing while faulted",
    "[remotealpaca][telescope][unit]") {
    Rig rig;
    rig.connect();
    rig.fault();
    auto& t = *rig.driver;
    const std::size_t from = rig.upstream.puts().size();
    require_alpaca_error([&] { t.slew_to_target_async(); }, AlpacaError::DriverException);
    require_alpaca_error([&] { t.slew_to_alt_az_async(60.0, 180.0); }, AlpacaError::DriverException);
    require_alpaca_error([&] { t.find_home(); }, AlpacaError::DriverException);
    require_alpaca_error([&] { t.unpark(); }, AlpacaError::DriverException);
    require_alpaca_error([&] { t.set_park(); }, AlpacaError::DriverException);
    require_alpaca_error([&] { t.sync_to_target(); }, AlpacaError::DriverException);
    require_alpaca_error([&] { t.sync_to_alt_az(30.0, 200.0); }, AlpacaError::DriverException);
    CHECK(rig.puts_from(from).empty());
}

// Falsified by: remotealpaca_telescope_driver.cpp:1017 write_setting's `require_frame()` removed (also :1027
// write_offset_setting's): a target, site or rate write is sent while disconnected or faulted.
TEST_CASE("Remote Alpaca Telescope Driver - target and site and rate writes send nothing while disconnected or faulted",
          "[remotealpaca][telescope][unit]") {
    Rig rig;
    auto& t = *rig.driver;
    require_alpaca_error([&] { t.set_site_latitude(10.0); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { t.set_declination_rate(1.0); }, AlpacaError::NotConnected);
    CHECK(rig.http.calls() == 0);
    rig.connect();
    rig.fault();
    const std::size_t from = rig.upstream.puts().size();
    require_alpaca_error([&] { t.set_target_right_ascension(1.0); }, AlpacaError::DriverException);
    require_alpaca_error([&] { t.set_site_latitude(10.0); }, AlpacaError::DriverException);
    require_alpaca_error([&] { t.set_declination_rate(1.0); }, AlpacaError::DriverException);
    require_alpaca_error([&] { t.set_tracking_rate(1); }, AlpacaError::DriverException);
    CHECK(rig.puts_from(from).empty());
}

// Falsified by: remotealpaca_telescope_driver.cpp:751 `util::check_sync_arguments(...)` removed.
TEST_CASE("Remote Alpaca Telescope Driver - a SyncToCoordinates out of range is InvalidValue and sends nothing",
          "[remotealpaca][telescope][unit]") {
    Rig rig;
    auto& t = *rig.driver;
    require_alpaca_error([&] { t.sync_to_coordinates(24.0, 0.0); }, AlpacaError::InvalidValue);
    rig.connect();
    const int before = rig.http.calls();
    require_alpaca_error([&] { t.sync_to_coordinates(0.0, 91.0); }, AlpacaError::InvalidValue);
    CHECK(rig.http.calls() == before);
}

// Falsified by: remotealpaca_telescope_driver.cpp:724 `started_motion(ctx)` removed.
TEST_CASE("Remote Alpaca Telescope Driver - Park reads Slewing true at once with no slew before it",
          "[remotealpaca][telescope][unit]") {
    Rig rig;
    rig.connect();
    REQUIRE_FALSE(rig.driver->get_slewing());
    rig.driver->park();
    CHECK(rig.driver->get_slewing());
}

// Falsified by: remotealpaca_telescope_driver.cpp:775 `ra.value` or `dec.value` replaced with true (the unread target
// is written as the position).
TEST_CASE("Remote Alpaca Telescope Driver - a SyncToTarget with one target never read leaves the position to the poll",
          "[remotealpaca][telescope][unit]") {
    for (const bool ra_known : {false, true}) {
        INFO((ra_known ? "Dec unread" : "RA unread"));
        Rig rig;
        rig.connect();
        auto& t = *rig.driver;
        remote::RemoteAlpacaClient other_client(
            rig.http.client(),
            {.host = "127.0.0.1", .port = kUpstreamPort, .device_type = "telescope", .device_number = 0}, 91);
        other_client.put("targetrightascension", {{"TargetRightAscension", "8"}});
        other_client.put("targetdeclination", {{"TargetDeclination", "40"}});
        if (ra_known) {
            t.set_target_right_ascension(8.0);
        } else {
            t.set_target_declination(40.0);
        }
        t.sync_to_target();
        CHECK(t.get_right_ascension() == 6.0);
        CHECK(t.get_declination() == 30.0);
    }
}

// Falsified by: remotealpaca_telescope_driver.cpp:892 `frame.sidereal_time.value` or `settings_.site_latitude.value`
// replaced with true (the model runs on a value never read).
TEST_CASE(
    "Remote Alpaca Telescope rate offsets - Altitude and Azimuth are the frame as read without SiderealTime or "
    "SiteLatitude",
    "[remotealpaca][telescope][unit]") {
    for (const char* member : {"siderealtime", "sitelatitude"}) {
        INFO(member);
        Rig rig(std::chrono::seconds(5));
        rig.upstream.set_error(member, 0x400, "not implemented");
        rig.connect();
        auto& t = *rig.driver;
        t.set_declination_rate(36.0);
        rig.clock.advance(std::chrono::seconds(2));             // short of the next poll
        REQUIRE(std::abs(t.get_declination() - 30.02) < 1e-9);  // the model runs
        CHECK(t.get_altitude() == 45.0);
        CHECK(t.get_azimuth() == 90.0);
    }
}

// #2923: a mount that moves at the rate offsets it took. The scripted RightAscension and Declination follow the fake
// task clock: they are set before each upstream call is answered, from the position at `since` plus the rates times
// the task-clock seconds since then. Declared before the Rig, so it outlives the hook the Rig's script holds.
namespace {
struct OffsetMount {
    std::mutex mutex;
    alpacacore::util::TaskClock::clock::time_point since{};
    double ra_hours = 6.0;  // the script's defaults
    double dec_degrees = 30.0;
    double ra_hours_per_second = 0.0;
    double dec_degrees_per_second = 0.0;

    void install(Rig& rig) {
        since = rig.clock.now();
        rig.upstream.set_call_hook([this, &rig] {
            std::lock_guard<std::mutex> lock(mutex);
            const double s = std::chrono::duration<double>(rig.clock.now() - since).count();
            char text[64];
            std::snprintf(text, sizeof text, "%.12f", ra_hours + ra_hours_per_second * s);
            rig.upstream.set("rightascension", text);
            std::snprintf(text, sizeof text, "%.12f", dec_degrees + dec_degrees_per_second * s);
            rig.upstream.set("declination", text);
        });
    }

    // From now on the mount moves at these rates, from where the old ones took it.
    void change(Rig& rig, double ra_per_second, double dec_per_second) {
        std::lock_guard<std::mutex> lock(mutex);
        const auto now = rig.clock.now();
        const double s = std::chrono::duration<double>(now - since).count();
        ra_hours += ra_hours_per_second * s;
        dec_degrees += dec_degrees_per_second * s;
        since = now;
        ra_hours_per_second = ra_per_second;
        dec_degrees_per_second = dec_per_second;
    }
};
}  // namespace

// #2923: ConformU's extended rate-offset test writes DeclinationRate or RightAscensionRate, reads the position, waits
// 10 s and reads it again, and needs the rate within 5 %. The frame is up to a poll period old, and the read just after
// the write shows the position at the write (the mount did not yet run the offset), so a position served from the
// frame as read comes out short by the frame's age at the second read. Served from the rate-offset model, both reads
// are the position at the time of the read, at any phase of the poll.
TEST_CASE("Remote Alpaca Telescope rate offsets - RightAscension and Declination move at the rate written",
          "[remotealpaca][telescope][unit]") {
    constexpr double kDecRate = 36.0;  // DeclinationRate: arcseconds per SI second
    constexpr double kRaRate = 0.6;    // RightAscensionRate: seconds of RA per sidereal second
    constexpr double kSiSecondsPerSiderealSecond = 0.9972695663;
    for (const int phase_ms : {250, 1000, 1750}) {
        CAPTURE(phase_ms);
        OffsetMount mount;
        Rig rig(std::chrono::seconds(2));
        mount.install(rig);
        rig.connect();
        auto& t = *rig.driver;
        const std::chrono::milliseconds phase{phase_ms};
        rig.clock.advance(phase);  // the write lands this long after the frame was measured
        // ConformU's 10 s: the polls land on their due times, so the frame is `phase` old at the second read too.
        const auto ten_seconds = [&] {
            rig.poll(std::chrono::seconds(2) - phase);
            for (int i = 0; i < 4; ++i) rig.poll(std::chrono::seconds(2));
            rig.clock.advance(phase);
        };

        mount.change(rig, 0.0, kDecRate / 3600.0);
        t.set_declination_rate(kDecRate);
        const double dec_start = t.get_declination();
        ten_seconds();
        const double dec_rate = (t.get_declination() - dec_start) * 3600.0 / 10.0;
        CAPTURE(dec_rate);
        CHECK(std::abs(dec_rate - kDecRate) <= 0.01 * kDecRate);
        mount.change(rig, 0.0, 0.0);
        t.set_declination_rate(0.0);

        mount.change(rig, kRaRate / 3600.0 / kSiSecondsPerSiderealSecond, 0.0);
        t.set_right_ascension_rate(kRaRate);
        const double ra_start = t.get_right_ascension();
        ten_seconds();
        const double ra_rate = (t.get_right_ascension() - ra_start) * 3600.0 / (10.0 / kSiSecondsPerSiderealSecond);
        CAPTURE(ra_rate);
        CHECK(std::abs(ra_rate - kRaRate) <= 0.01 * kRaRate);
        mount.change(rig, 0.0, 0.0);
        t.set_right_ascension_rate(0.0);
    }
}

// #2923: the model runs only while the frame says the mount tracks at the sidereal rate on its own, and the frame is
// fresh. In every other state Declination is the frame as read: 1 s after a poll it still reads what the poll
// measured, where the model would have moved it on by the offset (36 arcsec, 0.01 degree).
TEST_CASE("Remote Alpaca Telescope rate offsets - the frame is served as read where the model does not run",
          "[remotealpaca][telescope][unit]") {
    OffsetMount mount;
    Rig rig(std::chrono::seconds(2));
    mount.install(rig);
    rig.connect();
    auto& t = *rig.driver;
    mount.change(rig, 0.0, 36.0 / 3600.0);
    t.set_declination_rate(36.0);
    rig.poll(std::chrono::seconds(2));
    double moved = 0.01;  // the control: the model runs
    SECTION("the model runs") {}
    SECTION("Slewing") {
        rig.upstream.set("slewing", "true");
        moved = 0.0;
    }
    SECTION("IsPulseGuiding") {
        rig.upstream.set("ispulseguiding", "true");
        moved = 0.0;
    }
    SECTION("AtPark") {
        rig.upstream.set("atpark", "true");
        moved = 0.0;
    }
    SECTION("Tracking false") {
        rig.upstream.set("tracking", "false");
        moved = 0.0;
    }
    SECTION("a TrackingRate that is not sidereal") {
        t.set_tracking_rate(1);
        moved = 0.0;
    }
    CAPTURE(moved);
    rig.poll(std::chrono::seconds(2));  // a frame measured in that state
    const double measured = t.get_declination();
    rig.clock.advance(std::chrono::seconds(1));
    CHECK(std::abs(t.get_declination() - measured - moved) < 1e-9);
}

// #4022: a mount that cannot pulse guide is never guiding, so the missing IsPulseGuiding does not hold the model back.
TEST_CASE("Remote Alpaca Telescope rate offsets - the model runs for an upstream that cannot pulse guide",
          "[remotealpaca][telescope][unit]") {
    OffsetMount mount;
    Rig rig(std::chrono::seconds(2));
    rig.upstream.set("canpulseguide", "false");
    rig.upstream.set_error("ispulseguiding", 0x400, "IsPulseGuiding is not implemented");
    mount.install(rig);
    rig.connect();
    auto& t = *rig.driver;
    mount.change(rig, 0.0, 36.0 / 3600.0);
    t.set_declination_rate(36.0);
    rig.poll(std::chrono::seconds(2));
    const double measured = t.get_declination();
    rig.clock.advance(std::chrono::seconds(1));
    CHECK(std::abs(t.get_declination() - measured - 0.01) < 1e-9);
}

// #2923, decision 0010 rule 6: past max_age (two poll periods) the frame is stale and served as it is, never a position
// extrapolated from a link that stopped answering.
TEST_CASE("Remote Alpaca Telescope rate offsets - a stale frame is served as it is",
          "[remotealpaca][telescope][unit]") {
    OffsetMount mount;
    Rig rig(std::chrono::seconds(2));
    mount.install(rig);
    rig.connect();
    auto& t = *rig.driver;
    mount.change(rig, 0.0, 36.0 / 3600.0);
    t.set_declination_rate(36.0);
    rig.poll(std::chrono::seconds(2));
    const double measured = t.get_declination();
    remote::set_poll_paused_for_testing(t, true);
    rig.clock.advance(std::chrono::seconds(3));
    CHECK(std::abs(t.get_declination() - measured - 0.03) < 1e-9);  // fresh: the model, 3 s on
    rig.clock.advance(std::chrono::seconds(2));                     // 5 s old: stale
    CHECK(t.get_declination() == measured);
    remote::set_poll_paused_for_testing(t, false);
}

// #2923: a sync while an offset runs anchors the model at the synced position, now: Declination reads the synced
// value at once and moves on at the offset from there. Without the anchor, the synced position would be extrapolated
// from the time the held frame was measured.
TEST_CASE("Remote Alpaca Telescope rate offsets - a sync anchors the model at the synced position",
          "[remotealpaca][telescope][unit]") {
    OffsetMount mount;
    Rig rig(std::chrono::seconds(2));
    mount.install(rig);
    rig.connect();
    auto& t = *rig.driver;
    mount.change(rig, 0.0, 36.0 / 3600.0);
    t.set_declination_rate(36.0);
    rig.poll(std::chrono::seconds(2));
    rig.clock.advance(std::chrono::seconds(1));  // the held frame is 1 s old at the sync
    SECTION("SyncToCoordinates") { t.sync_to_coordinates(8.0, 40.0); }
    SECTION("SyncToTarget") {
        t.set_target_right_ascension(8.0);
        t.set_target_declination(40.0);
        t.sync_to_target();
    }
    CHECK(t.get_right_ascension() == 8.0);
    CHECK(t.get_declination() == 40.0);
    // Half a second on, short of the next poll (due 1 s after the sync): a poll would measure the scripted mount, which
    // does not take the sync, so a read that raced it would see the unsynced position.
    rig.clock.advance(std::chrono::milliseconds(500));
    CHECK(std::abs(t.get_declination() - 40.005) < 1e-9);
}

// #2923: AbortSlew, a MoveAxis stop, a Tracking write and SyncToAltAz drop the model. The rate write anchored it at
// the write (no poll since); after the command, Declination is the frame as read until a frame measured after the
// command anchors the model again, where the old anchor would have moved it on by the offset (36 arcsec, 0.01 degree).
TEST_CASE("Remote Alpaca Telescope rate offsets - a sync to an upstream-only target drops the old anchor",
          "[remotealpaca][telescope][unit]") {
    Rig rig(std::chrono::seconds(5));
    rig.connect();
    auto& telescope = *rig.driver;
    remote::RemoteAlpacaClient other_client(
        rig.http.client(), {.host = "127.0.0.1", .port = kUpstreamPort, .device_type = "telescope", .device_number = 0},
        91);
    other_client.put("targetrightascension", {{"TargetRightAscension", "8"}});
    other_client.put("targetdeclination", {{"TargetDeclination", "40"}});
    require_alpaca_error([&] { (void)telescope.get_target_declination(); }, AlpacaError::InvalidOperation);

    telescope.set_declination_rate(36.0);
    rig.clock.advance(std::chrono::seconds(1));
    REQUIRE(std::abs(telescope.get_declination() - 30.01) < 1e-9);
    telescope.sync_to_target();

    CHECK(telescope.get_right_ascension() == 6.0);
    CHECK(telescope.get_declination() == 30.0);
    rig.poll(std::chrono::seconds(4));
    CHECK(telescope.get_right_ascension() == 8.0);
    CHECK(telescope.get_declination() == 40.0);
}

TEST_CASE("Remote Alpaca Telescope rate offsets - a rate write carries forward the last tracking frame",
          "[remotealpaca][telescope][unit]") {
    Rig rig(std::chrono::seconds(5));
    rig.connect();
    auto& telescope = *rig.driver;
    telescope.set_declination_rate(36.0);
    rig.clock.advance(std::chrono::seconds(1));
    REQUIRE(std::abs(telescope.get_declination() - 30.01) < 1e-9);

    // A tracking write drops the anchor. The subsequent rate write uses the still-valid tracking frame.
    telescope.set_tracking(true);
    REQUIRE(telescope.get_declination() == 30.0);
    telescope.set_declination_rate(72.0);

    CHECK(std::abs(telescope.get_declination() - 30.01) < 1e-9);
    rig.clock.advance(std::chrono::seconds(1));
    CHECK(std::abs(telescope.get_declination() - 30.03) < 1e-9);
}

TEST_CASE("Remote Alpaca Telescope rate offsets - a command that moves the mount or turns Tracking drops the model",
          "[remotealpaca][telescope][unit]") {
    OffsetMount mount;
    Rig rig(std::chrono::seconds(2));
    mount.install(rig);
    rig.connect();
    auto& t = *rig.driver;
    mount.change(rig, 0.0, 36.0 / 3600.0);
    t.set_declination_rate(36.0);
    rig.clock.advance(std::chrono::seconds(1));
    double moved = 0.0;
    SECTION("the model runs") { moved = 0.01; }
    SECTION("AbortSlew") { t.abort_slew(); }
    SECTION("a MoveAxis stop") { t.move_axis(1, 0.0); }
    SECTION("a Tracking write") { t.set_tracking(true); }
    SECTION("SyncToAltAz") { t.sync_to_alt_az(45.0, 90.0); }
    CAPTURE(moved);
    CHECK(std::abs(t.get_declination() - 30.0 - moved) < 1e-9);  // the frame measured at Connect read 30
}

// The test's own RA/Dec to Alt/Az (azimuth from north through east), so the case does not lean on the driver's.
std::pair<double, double> horizontal(double ra_hours, double dec_degrees, double lst_hours, double latitude_degrees) {
    constexpr double kRad = 3.14159265358979323846 / 180.0;
    const double h = (lst_hours - ra_hours) * 15.0 * kRad;
    const double d = dec_degrees * kRad;
    const double p = latitude_degrees * kRad;
    const double alt = std::asin(std::sin(d) * std::sin(p) + std::cos(d) * std::cos(p) * std::cos(h)) / kRad;
    const double az =
        std::atan2(-std::cos(d) * std::sin(h), std::sin(d) * std::cos(p) - std::cos(d) * std::cos(h) * std::sin(p)) /
        kRad;
    return {alt, az};
}

// While the rate-offset model serves RightAscension and Declination, Altitude and Azimuth (and DeviceState with them)
// move with them: the frame's value plus the change from the frame's position at the frame's SiderealTime to the served
// position at the served SiderealTime, both at the site latitude. Where the model does not run, the frame as read.
TEST_CASE("Remote Alpaca Telescope rate offsets - Altitude and Azimuth follow the served position",
          "[remotealpaca][telescope][unit]") {
    Rig rig(std::chrono::seconds(5));
    rig.connect();
    auto& t = *rig.driver;
    t.set_declination_rate(36.0);
    t.set_right_ascension_rate(0.6);
    // The frame measured at Connect, from the script: RA 6 h, Dec 30, SiderealTime 12.5 h, Altitude 45, Azimuth 90, at
    // SiteLatitude 51.5.
    const auto then = horizontal(6.0, 30.0, 12.5, 51.5);
    rig.clock.advance(std::chrono::seconds(2));  // short of the next poll: the frame is 2 s old
    SECTION("the model runs") {
        const auto now = horizontal(t.get_right_ascension(), t.get_declination(), t.get_sidereal_time(), 51.5);
        const double d_alt = now.first - then.first;
        const double d_az = now.second - then.second;
        CAPTURE(d_alt, d_az);
        REQUIRE(std::abs(d_alt) > 1e-3);
        CHECK(std::abs(t.get_altitude() - (45.0 + d_alt)) < 1e-9);
        CHECK(std::abs(std::remainder(t.get_azimuth() - (90.0 + d_az), 360.0)) < 1e-9);
    }
    SECTION("a TrackingRate that is not sidereal: the frame as read") {
        t.set_tracking_rate(1);
        CHECK(t.get_altitude() == 45.0);
        CHECK(t.get_azimuth() == 90.0);
    }
}

// Falsified by: remotealpaca_telescope_driver.cpp:917 `* kSiderealPerSolar` replaced with `/` (RightAscensionRate is
// converted 0.55 % slow).
TEST_CASE("Remote Alpaca Telescope rate offsets - RightAscensionRate is seconds of RA per sidereal second",
          "[remotealpaca][telescope][unit]") {
    Rig rig(std::chrono::seconds(5));
    rig.connect();
    auto& t = *rig.driver;
    t.set_right_ascension_rate(0.6);
    rig.clock.advance(std::chrono::seconds(1));
    CHECK(std::abs(t.get_right_ascension() - (6.0 + 0.6 * 1.00273790935 / 3600.0)) < 1e-10);
}

// Falsified by: remotealpaca_telescope_driver.cpp:931 `answer.value` replaced with true (an erroring Tracking, Slewing,
// IsPulseGuiding or AtPark is read from the empty value), :946 `frame.right_ascension.value` or
// `frame.declination.value` replaced with true (the other coordinate runs on the model).
TEST_CASE("Remote Alpaca Telescope rate offsets - a frame member the model needs that answers an error stops the model",
          "[remotealpaca][telescope][unit]") {
    for (const char* member : {"tracking", "slewing", "ispulseguiding", "atpark", "rightascension", "declination"}) {
        INFO(member);
        const bool dec_errs = std::string(member) == "declination";
        Rig rig(std::chrono::seconds(5));
        rig.upstream.set_error(member, 0x400, "not implemented");
        rig.connect();
        auto& t = *rig.driver;
        if (dec_errs) {
            t.set_right_ascension_rate(0.6);
        } else {
            t.set_declination_rate(36.0);
        }
        rig.clock.advance(std::chrono::seconds(1));  // short of the next poll
        if (dec_errs) {
            CHECK(t.get_right_ascension() == 6.0);
        } else {
            CHECK(t.get_declination() == 30.0);
        }
    }
}

// Falsified by: remotealpaca_telescope_driver.cpp:935 the `std::none_of(axis_moving_ ...)` gate replaced with true
// (the model runs during this server's MoveAxis on an upstream that reads Slewing false).
TEST_CASE("Remote Alpaca Telescope rate offsets - the model does not run while this server's MoveAxis runs",
          "[remotealpaca][telescope][unit]") {
    Rig rig(std::chrono::seconds(5));
    rig.connect();
    auto& t = *rig.driver;
    t.set_declination_rate(36.0);
    t.move_axis(1, 1.0);
    rig.upstream.set("slewing", "false");  // an upstream that does not count MoveAxis as a slew
    rig.poll(std::chrono::seconds(5));
    const double measured = t.get_declination();
    rig.clock.advance(std::chrono::seconds(1));
    CHECK(t.get_declination() == measured);
}

// Falsified by: remotealpaca_telescope_driver.cpp:950 `offset_model_.predates(frame.position_at)` replaced with true
// (the model stays on the anchor of the rate write and never takes a newer frame).
TEST_CASE("Remote Alpaca Telescope rate offsets - a frame measured after the rate write anchors the model",
          "[remotealpaca][telescope][unit]") {
    Rig rig(std::chrono::seconds(2));
    rig.connect();
    auto& t = *rig.driver;
    t.set_declination_rate(36.0);
    rig.upstream.set("declination", "50");
    rig.poll(std::chrono::seconds(2));
    rig.clock.advance(std::chrono::seconds(1));
    CHECK(std::abs(t.get_declination() - 50.01) < 1e-9);
}

// Falsified by: remotealpaca_telescope_driver.cpp:968 `held` replaced with false (the rate write after a sync carries
// the frame forward over the synced anchor).
TEST_CASE("Remote Alpaca Telescope rate offsets - a rate write right after a sync holds the synced position",
          "[remotealpaca][telescope][unit]") {
    Rig rig(std::chrono::seconds(5));
    rig.connect();
    auto& t = *rig.driver;
    t.set_declination_rate(36.0);
    rig.clock.advance(std::chrono::seconds(1));
    t.sync_to_coordinates(8.0, 40.0);
    t.set_declination_rate(72.0);
    CHECK(t.get_declination() == 40.0);
}

// Falsified by: remotealpaca_telescope_driver.cpp:986 the sync's `offset_model_.drop(now)` removed (the next rate
// write takes the anchor from before the sync).
TEST_CASE(
    "Remote Alpaca Telescope rate offsets - a sync with no offset running leaves no anchor for the next rate write",
    "[remotealpaca][telescope][unit]") {
    Rig rig(std::chrono::seconds(5));
    rig.connect();
    auto& t = *rig.driver;
    t.set_declination_rate(36.0);
    rig.clock.advance(std::chrono::seconds(1));
    t.set_declination_rate(0.0);
    t.sync_to_coordinates(8.0, 40.0);
    t.set_declination_rate(36.0);
    CHECK(t.get_right_ascension() == 8.0);
    CHECK(t.get_declination() == 40.0);
}

// Falsified by: remotealpaca_telescope_driver.cpp:968 `frame.right_ascension.value` or `frame.declination.value`
// replaced with true (a rate write over a frame with no position stores an anchor read from the empty value, and a
// frame sampled before the write but published after it serves that anchor).
TEST_CASE(
    "Remote Alpaca Telescope rate offsets - a frame sampled before a rate write that had no position is served as read",
    "[remotealpaca][telescope][unit]") {
    for (const char* member : {"rightascension", "declination"}) {
        INFO(member);
        const bool ra = std::string(member) == "rightascension";
        alpacacore::test::Latch sampled;
        std::atomic<bool> hold{true};
        std::atomic<std::uint64_t> base{0};
        std::atomic<bool> entered{false};
        Rig rig(std::chrono::seconds(5));
        rig.connect();
        auto& t = *rig.driver;
        rig.upstream.set_error(member, 0x400, "not implemented");
        rig.poll(std::chrono::seconds(5));  // the held frame has no position
        rig.upstream.set(member, ra ? "7" : "50");
        rig.http.set_responder([&](const alpacacore::test::FakeHttpClient::Request& request) {
            // The next poll has read RightAscension (its position time) and waits at Declination.
            if (request.url.find("/declination?") != std::string::npos && hold.exchange(false)) sampled.block();
            return rig.upstream.answer(request);
        });
        rig.clock.advance(std::chrono::seconds(5));
        REQUIRE(sampled.wait_entered());
        rig.clock.advance(std::chrono::milliseconds(100));  // the write lands after the frame's position time
        remote::seams_for_testing(t).command.set([&] {
            base = rig.clock.now_calls();
            entered = true;
        });
        std::thread writer([&] { t.set_declination_rate(36.0); });
        // The re-anchor reads the clock, then the held frame: two now() calls before its PUT waits for the poll.
        const bool reanchored = alpacacore::test::wait_until([&] { return entered.load(); }, kRendezvous) &&
                                rig.clock.wait_for_now_calls(base + 2, kRendezvous);
        sampled.release();
        writer.join();
        remote::seams_for_testing(t).command.set({});
        REQUIRE(reanchored);
        REQUIRE(rig.clock.wait_for_woken_settled(kRendezvous));
        if (ra) {
            CHECK(t.get_right_ascension() == 7.0);
        } else {
            CHECK(t.get_declination() == 50.0);
        }
    }
}

TEST_CASE(
    "Remote Alpaca Telescope Driver - SlewToCoordinatesAsync is forwarded and Slewing and the targets read at once",
    "[remotealpaca][telescope][unit]") {
    Rig rig;
    rig.upstream.hold_motion(true);
    rig.connect();
    auto& t = *rig.driver;
    t.slew_to_coordinates_async(10.5, -20.0);
    // Written through: Slewing before any poll, the targets as the upstream set them; RA stays the measured one.
    CHECK(t.get_slewing());
    CHECK(t.get_target_right_ascension() == 10.5);
    CHECK(t.get_target_declination() == -20.0);
    CHECK(t.get_right_ascension() == 6.0);
    rig.poll();
    CHECK(t.get_slewing());  // the upstream still slews
    rig.upstream.finish_motion();
    rig.poll();
    CHECK_FALSE(t.get_slewing());
    CHECK(t.get_right_ascension() == 10.5);
    CHECK(t.get_declination() == -20.0);
    // SlewToTargetAsync and SlewToAltAzAsync: forwarded, Slewing at once.
    t.slew_to_target_async();
    CHECK(t.get_slewing());
    rig.upstream.finish_motion();
    rig.poll();
    t.slew_to_alt_az_async(60.0, 180.0);
    CHECK(t.get_slewing());
    rig.upstream.finish_motion();
    rig.poll();
    CHECK(t.get_altitude() == 60.0);
    CHECK(t.get_azimuth() == 180.0);
    const auto puts = rig.upstream.puts();
    CHECK(std::count(puts.begin(), puts.end(), "slewtocoordinatesasync") == 1);
    CHECK(std::count(puts.begin(), puts.end(), "slewtotargetasync") == 1);
    CHECK(std::count(puts.begin(), puts.end(), "slewtoaltazasync") == 1);
}

// The motion model behind the ConformU row's upstream: an Alt/Az slew ends on the Alt/Az asked for, not on the RA that
// Alt/Az had when the slew started.
TEST_CASE("Remote Alpaca Telescope Driver - a modelled upstream lands an Alt/Az slew on its Alt/Az",
          "[remotealpaca][telescope][unit]") {
    Rig rig;
    rig.upstream.enable_mount_motion([&clock = rig.clock] {
        return std::chrono::sys_days{std::chrono::year{2026} / 1 / 1} + clock.now().time_since_epoch();
    });
    rig.connect();
    auto& t = *rig.driver;
    t.set_tracking(false);
    t.slew_to_alt_az_async(30.0, 90.0);
    rig.poll();
    REQUIRE(t.get_slewing());
    for (int i = 0; i < 60 && t.get_slewing(); ++i) rig.poll();
    REQUIRE_FALSE(t.get_slewing());
    CHECK(std::abs(t.get_altitude() - 30.0) < 0.01);
    CHECK(std::abs(t.get_azimuth() - 90.0) < 0.01);
}

// A slew writes Slewing true; only a poll measured after it writes it false. A frame measured before a slew that ended
// at once upstream is no proof either way, so it never reads false before the next poll.
TEST_CASE("Remote Alpaca Telescope Driver - Slewing reads true after a slew until a poll measures the mount",
          "[remotealpaca][telescope][unit]") {
    Rig rig;
    rig.connect();
    auto& t = *rig.driver;
    t.slew_to_coordinates_async(1.0, 2.0);  // the scripted upstream lands at once
    CHECK(t.get_slewing());
    t.park();
    CHECK(t.get_slewing());
    CHECK_FALSE(t.get_at_park());  // AtPark is the poll's
    rig.poll();
    CHECK_FALSE(t.get_slewing());
    CHECK(t.get_at_park());
    // Unpark sets AtPark itself: written through.
    t.unpark();
    CHECK_FALSE(t.get_at_park());
    t.find_home();
    CHECK(t.get_slewing());
    rig.poll();
    CHECK(t.get_at_home());
}

TEST_CASE("Remote Alpaca Telescope Driver - the settings and the targets are forwarded and written through",
          "[remotealpaca][telescope][unit]") {
    Rig rig;
    rig.connect();
    auto& t = *rig.driver;
    // An unset upstream target answers the upstream's own error, unchanged; each setter writes its own only.
    CHECK(alpaca_error_message([&] { (void)t.get_target_right_ascension(); }, AlpacaError::InvalidOperation) ==
          kPrefix + "TargetRightAscension has not been set");
    t.set_target_right_ascension(5.5);
    CHECK(t.get_target_right_ascension() == 5.5);
    require_alpaca_error([&] { (void)t.get_target_declination(); }, AlpacaError::InvalidOperation);
    t.set_target_declination(20.25);
    CHECK(t.get_target_declination() == 20.25);
    t.set_tracking(false);
    CHECK_FALSE(t.get_tracking());
    t.set_tracking_rate(2);
    CHECK(t.get_tracking_rate() == 2);
    t.set_right_ascension_rate(0.5);
    CHECK(t.get_right_ascension_rate() == 0.5);
    t.set_declination_rate(-0.25);
    CHECK(t.get_declination_rate() == -0.25);
    t.set_guide_rate_declination(0.002);
    CHECK(t.get_guide_rate().dec == 0.002);
    CHECK(t.get_guide_rate().ra == 0.004178);  // the other axis is not written back
    t.set_site_latitude(-33.5);
    t.set_site_longitude(151.0);
    t.set_site_elevation(120.0);
    t.set_does_refraction(true);
    t.set_slew_settle_time(3);
    CHECK(t.get_site_latitude() == -33.5);
    CHECK(t.get_site_longitude() == 151.0);
    CHECK(t.get_site_elevation() == 120.0);
    CHECK(t.get_does_refraction());
    CHECK(t.get_slew_settle_time() == 3);
    const auto puts = rig.upstream.puts();
    CHECK(std::count(puts.begin(), puts.end(), "guideraterightascension") == 0);
    // The upstream holds them: the next Connect reads them back.
    t.set_connected(false);
    rig.connect();
    CHECK(t.get_target_right_ascension() == 5.5);
    CHECK(t.get_site_latitude() == -33.5);
    CHECK(t.get_tracking_rate() == 2);
    CHECK_FALSE(t.get_tracking());
    // A write the upstream refuses passes its error through and writes nothing.
    rig.upstream.set_put_error("trackingrate", 0x401, "TrackingRate 3 is not supported");
    CHECK(alpaca_error_message([&] { t.set_tracking_rate(3); }, AlpacaError::InvalidValue) ==
          kPrefix + "TrackingRate 3 is not supported");
    CHECK(t.get_tracking_rate() == 2);
}

TEST_CASE("Remote Alpaca Telescope Driver - PulseGuide, syncs and DestinationSideOfPier are forwarded",
          "[remotealpaca][telescope][unit]") {
    Rig rig;
    rig.connect();
    auto& t = *rig.driver;
    t.pulse_guide(2, 500);
    CHECK(t.get_is_pulse_guiding());  // written through
    rig.poll();
    CHECK(t.get_is_pulse_guiding());  // the upstream still pulses
    rig.upstream.finish_pulse();
    rig.poll();
    CHECK_FALSE(t.get_is_pulse_guiding());
    t.sync_to_coordinates(8.0, 40.0);
    CHECK(t.get_right_ascension() == 8.0);
    CHECK(t.get_declination() == 40.0);
    CHECK(t.get_target_right_ascension() == 8.0);  // read back from the upstream
    t.sync_to_alt_az(30.0, 200.0);
    CHECK(t.get_altitude() == 30.0);
    CHECK(t.get_azimuth() == 200.0);
    t.sync_to_target();
    t.set_park();
    rig.upstream.set("destinationsideofpier", "1");
    CHECK(t.get_destination_side_of_pier(3.0, 10.0) == 1);
    const auto requests = rig.http.requests();
    const bool asked = std::any_of(requests.begin(), requests.end(), [](const auto& r) {
        return r.url.find("/destinationsideofpier?RightAscension=3&Declination=10&") != std::string::npos;
    });
    CHECK(asked);
    const auto puts = rig.upstream.puts();
    CHECK(std::count(puts.begin(), puts.end(), "synctotarget") == 1);
    CHECK(std::count(puts.begin(), puts.end(), "setpark") == 1);
}

// #4022: ITelescopeV4 wants PropertyNotImplemented for IsPulseGuiding and MethodNotImplemented for PulseGuide where
// CanPulseGuide is false, whatever the upstream answers. Neither is asked of it, and DeviceState leaves the member out.
TEST_CASE(
    "Remote Alpaca Telescope Driver - pulse guiding is not implemented where the upstream's CanPulseGuide is false",
    "[remotealpaca][telescope][unit]") {
    Rig rig;
    rig.upstream.set("canpulseguide", "false");  // its IsPulseGuiding still answers false, and it takes a PulseGuide
    auto& t = *rig.driver;
    const auto guiding = [&t] { return error_code_of([&] { (void)t.get_is_pulse_guiding(); }); };
    const auto pulse = [&t] { return error_code_of([&] { t.pulse_guide(0, 100); }); };
    CHECK(guiding() == AlpacaError::NotConnected);
    CHECK(pulse() == AlpacaError::NotConnected);
    rig.connect();
    for (int polls = 0; polls < 2; ++polls) {
        CHECK(guiding() == AlpacaError::PropertyNotImplemented);
        CHECK(pulse() == AlpacaError::MethodNotImplemented);
        const auto state = t.get_device_state();
        REQUIRE_FALSE(state.empty());
        CHECK(std::none_of(state.begin(), state.end(), [](const auto& s) { return s.name == "IsPulseGuiding"; }));
        rig.poll();
    }
    require_alpaca_error([&] { t.pulse_guide(4, 100); }, AlpacaError::InvalidValue);  // the argument first
    rig.fault();
    CHECK(pulse() == AlpacaError::MethodNotImplemented);
    CHECK(rig.upstream.calls("ispulseguiding") == 0);
    CHECK(rig.upstream.calls("pulseguide") == 0);
    t.set_connected(false);
    CHECK(guiding() == AlpacaError::NotConnected);
    CHECK(pulse() == AlpacaError::NotConnected);
}

// #4022: a CanPulseGuide that did not read says nothing about the mount, so the upstream judges the call.
TEST_CASE("Remote Alpaca Telescope Driver - PulseGuide is forwarded where the upstream's CanPulseGuide did not read",
          "[remotealpaca][telescope][unit]") {
    Rig rig;
    rig.upstream.set_error("canpulseguide", 0x500, "busy");
    rig.connect();
    rig.driver->pulse_guide(0, 100);
    CHECK(rig.upstream.calls("pulseguide") == 1);
    rig.poll();
    CHECK(rig.driver->get_is_pulse_guiding());  // the upstream's answer
}

// #1753 ConformU against the ASCOM Alpaca Simulators: SyncToTarget forwarded the sync but left the frame alone, so
// RightAscension and Declination read the position before the sync until the next poll (ConformU: "Synced to sync
// position 3598.5 arc seconds away from RA target"). The synced position is the targets, written through as the
// other two syncs write theirs.
TEST_CASE("Remote Alpaca Telescope Driver - SyncToTarget writes the targets through as the synced position",
          "[remotealpaca][telescope][unit]") {
    Rig rig;
    rig.connect();
    auto& t = *rig.driver;
    t.set_target_right_ascension(9.5);
    t.set_target_declination(-20.0);
    t.sync_to_target();
    CHECK(t.get_right_ascension() == 9.5);
    CHECK(t.get_declination() == -20.0);
}

TEST_CASE("Remote Alpaca Telescope Driver - Value range validation", "[remotealpaca][telescope][unit]") {
    SECTION("an argument out of every telescope's range is InvalidValue before NotConnected, and sends nothing") {
        Rig rig;
        auto& t = *rig.driver;
        require_alpaca_error([&] { t.slew_to_coordinates_async(24.0, 0.0); }, AlpacaError::InvalidValue);
        require_alpaca_error([&] { t.slew_to_alt_az_async(-91.0, 0.0); }, AlpacaError::InvalidValue);
        require_alpaca_error([&] { t.move_axis(3, 1.0); }, AlpacaError::InvalidValue);
        require_alpaca_error([&] { t.pulse_guide(4, 10); }, AlpacaError::InvalidValue);
        require_alpaca_error([&] { t.pulse_guide(0, 60001); }, AlpacaError::InvalidValue);
        require_alpaca_error([&] { t.set_side_of_pier(-1); }, AlpacaError::InvalidValue);
        require_alpaca_error([&] { t.set_site_elevation(10001.0); }, AlpacaError::InvalidValue);
        require_alpaca_error([&] { t.set_site_latitude(nan()); }, AlpacaError::InvalidValue);
        require_alpaca_error([&] { t.set_tracking_rate(-1); }, AlpacaError::InvalidValue);
        require_alpaca_error([&] { t.set_guide_rate({-0.1, 0.0}); }, AlpacaError::InvalidValue);
        require_alpaca_error([&] { (void)t.get_axis_rate_ranges(-1); }, AlpacaError::InvalidValue);
        rig.connect();
        const int before = rig.http.calls();
        require_alpaca_error([&] { t.move_axis(0, nan()); }, AlpacaError::InvalidValue);
        require_alpaca_error([&] { t.sync_to_alt_az(0.0, 361.0); }, AlpacaError::InvalidValue);
        require_alpaca_error([&] { (void)t.get_destination_side_of_pier(0.0, 91.0); }, AlpacaError::InvalidValue);
        CHECK(rig.http.calls() == before);
    }
    SECTION("an argument inside the shared ranges goes to the upstream, and its InvalidValue passes through") {
        Rig rig;
        rig.connect();
        CHECK(alpaca_error_message([&] { rig.driver->move_axis(0, 5.0); }, AlpacaError::InvalidValue) ==
              kPrefix + "MoveAxis rate 5 is too fast");
        CHECK_FALSE(rig.driver->get_slewing());  // a refused move writes nothing through
        CHECK(rig.upstream.calls("moveaxis") == 1);
    }
    SECTION("the factory refuses each config field out of range before any network call") {
        alpacacore::test::FakeTaskClock clock;
        alpacacore::test::FakeHttpClient http;
        for (const auto bad : {std::chrono::seconds(0), std::chrono::seconds(61)}) {
            require_alpaca_error(
                [&] { (void)remote::create_remotealpaca_telescope(0, Rig::config(bad), http.client(), {}, clock); },
                AlpacaError::InvalidValue);
        }
        remote::RemoteDeviceConfig config = Rig::config(std::chrono::seconds(2));
        config.port = 65536;
        require_alpaca_error([&] { (void)remote::create_remotealpaca_telescope(0, config, http.client(), {}, clock); },
                             AlpacaError::InvalidValue);
        CHECK(http.calls() == 0);
    }
}

TEST_CASE("Remote Alpaca Telescope Driver - AbortSlew and MoveAxis stops are forwarded while faulted, nothing else",
          "[remotealpaca][telescope][unit]") {
    Rig rig;
    rig.upstream.hold_motion(true);
    rig.connect();
    auto& t = *rig.driver;
    t.slew_to_coordinates_async(10.0, 10.0);
    t.move_axis(1, 2.0);
    rig.fault();
    // Faulted: the frame is refused with DriverException, the Connect's reads still answer (static metadata).
    CHECK(alpaca_error_message([&] { (void)t.get_slewing(); }, AlpacaError::DriverException)
              .find("communications compromised") != std::string::npos);
    require_alpaca_error([&] { (void)t.get_right_ascension(); }, AlpacaError::DriverException);
    require_alpaca_error([&] { (void)t.get_tracking(); }, AlpacaError::DriverException);
    CHECK(t.get_can_park());
    CHECK(t.get_site_latitude() == 51.5);
    const std::size_t from = rig.upstream.puts().size();
    // The safety stops go out.
    t.move_axis(1, 0.0);
    t.abort_slew();
    // The commands that need the link are refused and send nothing.
    require_alpaca_error([&] { t.move_axis(0, 1.0); }, AlpacaError::DriverException);
    require_alpaca_error([&] { t.slew_to_coordinates_async(1.0, 1.0); }, AlpacaError::DriverException);
    require_alpaca_error([&] { t.park(); }, AlpacaError::DriverException);
    require_alpaca_error([&] { t.pulse_guide(0, 100); }, AlpacaError::DriverException);
    require_alpaca_error([&] { t.set_tracking(false); }, AlpacaError::DriverException);
    require_alpaca_error([&] { t.sync_to_coordinates(1.0, 1.0); }, AlpacaError::DriverException);
    require_alpaca_error([&] { (void)t.get_destination_side_of_pier(1.0, 1.0); }, AlpacaError::DriverException);
    CHECK(rig.puts_from(from) == std::vector<std::string>{"moveaxis 1 0", "abortslew"});
    // The next good poll clears the fault: the upstream stopped.
    rig.poll();
    CHECK(t.get_link_fault().empty());
    CHECK_FALSE(t.get_slewing());
    CHECK_FALSE(rig.upstream.axis_moving(1));
}

// Commands reach the upstream in caller order (UpstreamProxy's command order mutex): an AbortSlew sent while a slew's
// body is held before its PUT waits for that slew, so the mount never slews after the abort.
TEST_CASE("Remote Alpaca Telescope Driver - an AbortSlew sent during a slew reaches the upstream after the slew",
          "[remotealpaca][telescope][unit]") {
    Rig rig;
    rig.upstream.hold_motion(true);
    rig.connect();
    alpacacore::test::Latch slew_body;
    std::atomic<bool> held{false};  // only the first body (the slew's) holds
    remote::seams_for_testing(*rig.driver).command.set([&] {
        if (!held.exchange(true)) slew_body.block();
    });
    std::thread slewer([&] { rig.driver->slew_to_coordinates_async(12.0, 45.0); });
    REQUIRE(slew_body.wait_entered());
    // The AbortSlew's caller finds the slew's command running and waits for it: the hook marks the moment.
    alpacacore::test::Latch abort_waits;
    remote::seams_for_testing(*rig.driver).command_waiting.set([&] { abort_waits.block(); });
    std::thread aborter([&] { rig.driver->abort_slew(); });
    CHECK(abort_waits.wait_entered());  // CHECK, not REQUIRE: the threads are joined below either way
    CHECK(rig.upstream.calls("abortslew") == 0);
    abort_waits.release();
    slew_body.release();
    slewer.join();
    aborter.join();
    const auto puts = rig.upstream.puts();
    REQUIRE(puts.size() >= 2);
    CHECK(puts[puts.size() - 2] == "slewtocoordinatesasync");
    CHECK(puts.back() == "abortslew");
    rig.poll();
    CHECK_FALSE(rig.driver->get_slewing());
}

// Falsified by: upstream_proxy.h:200:59 (connected() without the module's loss latch, so a stored setting is served
// after a getter latched the loss with the poll paused).
TEST_CASE("Remote Alpaca Telescope Driver - a stored setting is refused once a getter latched the loss",
          "[remotealpaca][telescope][unit]") {
    Rig rig;
    rig.connect();
    auto& t = *rig.driver;
    CHECK(t.get_site_latitude() == 51.5);
    remote::set_poll_paused_for_testing(t, true);
    rig.poll(alpacacore::util::kLinkStalenessBound);
    require_alpaca_error([&] { (void)t.get_right_ascension(); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)t.get_site_latitude(); }, AlpacaError::NotConnected);
}

// Falsified by: upstream_proxy.h:433:14 (the NotConnected text always names a loss).
TEST_CASE("Remote Alpaca Telescope Driver - NotConnected says so before a Connect and names the loss after one",
          "[remotealpaca][telescope][unit]") {
    Rig rig;
    CHECK(alpaca_error_message([&] { (void)rig.driver->get_right_ascension(); }, AlpacaError::NotConnected) ==
          "Device not connected");
    rig.connect();
    rig.lose();
    const std::string text =
        alpaca_error_message([&] { (void)rig.driver->get_right_ascension(); }, AlpacaError::NotConnected);
    CHECK(text.rfind("Upstream 127.0.0.1:11111 device 0 lost (", 0) == 0);
    CHECK(text.find("; Connect again when it answers") != std::string::npos);
}

// Falsified by: upstream_proxy.h:317:21 and :317:28 (a Connect whose first frame fails reports the generic "did not
// start" text, not the probe's own error).
TEST_CASE("Remote Alpaca Telescope Driver - a Connect whose first frame fails reports the probe's error",
          "[remotealpaca][telescope][unit]") {
    Rig rig;
    rig.http.set_responder([&](const alpacacore::test::FakeHttpClient::Request& request) {
        if (request.method == "GET" && request.url.find("/rightascension?") != std::string::npos) {
            return alpacacore::util::HttpResponse{500, "", {}};
        }
        return rig.upstream.answer(request);
    });
    const std::string text =
        alpaca_error_message([&] { rig.driver->set_connected(true); }, AlpacaError::DriverException);
    CHECK(text.find("HTTP status 500 for rightascension") != std::string::npos);
    CHECK(text.find("state poll did not start") == std::string::npos);
}

// Falsified by: upstream_proxy.h:271:9 (Connect no longer waits for a command body of the lost session).
TEST_CASE("Remote Alpaca Telescope Driver - a Connect waits for a command body left from a lost session",
          "[remotealpaca][telescope][unit]") {
    Rig rig;
    rig.connect();
    rig.clock.set_track_task_starts(false);  // the held body below never reaches the clock
    alpacacore::test::Latch body;
    remote::seams_for_testing(*rig.driver).command.set([&] { body.block(); });
    std::thread sync([&] { (void)error_code_of([&] { rig.driver->sync_to_alt_az(60.0, 90.0); }); });
    REQUIRE(body.wait_entered());
    rig.lose();
    std::atomic<bool> returned{false};
    std::thread connecter([&] {
        rig.driver->set_connected(true);
        returned.store(true);
    });
    const bool early = alpacacore::test::wait_until([&] { return returned.load(); }, std::chrono::milliseconds(300));
    body.release();
    sync.join();
    connecter.join();
    CHECK_FALSE(early);
    CHECK(rig.driver->get_connected());
}

TEST_CASE("Remote Alpaca Telescope Driver - Connect and Disconnect are forwarded to the upstream",
          "[remotealpaca][telescope][unit]") {
    SECTION("Platform 7 upstream (ITelescopeV4): Connect and Disconnect") {
        Rig rig;
        rig.connect();
        CHECK(rig.upstream.calls("connect") == 1);
        CHECK(rig.upstream.upstream_connected());
        rig.driver->set_connected(false);
        CHECK(rig.upstream.calls("disconnect") == 1);
        CHECK_FALSE(rig.upstream.upstream_connected());
    }
    SECTION("an ITelescopeV3 upstream has no Connect: Connected") {
        Rig rig;
        rig.upstream.set("interfaceversion", "3");
        rig.connect();
        CHECK(rig.upstream.calls("connect") == 0);
        CHECK(rig.upstream.upstream_connected());
        CHECK(rig.driver->get_right_ascension() == 6.0);
        rig.driver->set_connected(false);
        CHECK_FALSE(rig.upstream.upstream_connected());
    }
    SECTION("an ITelescopeV2 upstream is refused, and left as the Connect found it") {
        Rig rig;
        rig.upstream.set("interfaceversion", "2");
        const std::string text =
            alpaca_error_message([&] { rig.driver->set_connected(true); }, AlpacaError::DriverException);
        CHECK(text ==
              "Upstream 127.0.0.1:11111 device 0 is an ITelescopeV2; a Remote Alpaca telescope needs "
              "ITelescopeV3 or later");
        CHECK_FALSE(rig.driver->get_connected());
        CHECK_FALSE(rig.upstream.upstream_connected());
        CHECK(rig.upstream.calls("canpark") == 0);
    }
}

TEST_CASE("Remote Alpaca Telescope Driver - State machine contracts", "[remotealpaca][telescope][unit]") {
    Rig rig;
    auto& t = *rig.driver;
    CHECK_FALSE(t.get_connected());
    CHECK(t.get_device_state().empty());
    require_alpaca_error([&] { (void)t.get_slewing(); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)t.get_utc_date(); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { t.abort_slew(); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { t.move_axis(0, 0.0); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { t.park(); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)t.get_destination_side_of_pier(1.0, 1.0); }, AlpacaError::NotConnected);
    CHECK(rig.http.calls() == 0);

    rig.connect();
    CHECK_FALSE(t.get_slewing());  // idle after Connect
    CHECK_FALSE(t.get_is_pulse_guiding());
    const auto state = t.get_device_state();
    REQUIRE(state.size() == 13);  // the twelve ITelescopeV4 members and TimeStamp
    CHECK(state.back().name == "TimeStamp");
    t.set_connected(true);  // idempotent: no second forward
    CHECK(rig.upstream.calls("connect") == 1);

    // A refused command is a lost link at once (decision 0009 point 2(a)): NotConnected, and AbortSlew too.
    rig.http.refuse_next(1);
    require_alpaca_error([&] { t.slew_to_coordinates_async(1.0, 1.0); }, AlpacaError::NotConnected);
    CHECK_FALSE(t.get_connected());
    CHECK(t.get_device_state().empty());
    require_alpaca_error([&] { t.abort_slew(); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)t.get_slewing(); }, AlpacaError::NotConnected);
    CHECK(t.get_link_fault().find("connection refused") != std::string::npos);
    // Nothing relinks by itself (decision 0009 rule 4): the poll ended.
    const int calls = rig.http.calls();
    rig.clock.advance(std::chrono::seconds(60));
    CHECK(rig.http.calls() == calls);
    // Only the client's Connect relinks.
    rig.connect();
    CHECK(t.get_link_fault().empty());
    CHECK(t.get_right_ascension() == 6.0);
    t.set_connected(false);
    require_alpaca_error([&] { (void)t.get_right_ascension(); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)t.get_site_latitude(); }, AlpacaError::NotConnected);
}

TEST_CASE("Remote Alpaca Telescope Driver - members it does not proxy are not implemented",
          "[remotealpaca][telescope][unit]") {
    Rig rig;
    auto& t = *rig.driver;
    // The synchronous slews (deprecated in ITelescopeV4): the arguments and the connection first, then
    // NotImplemented, never forwarded.
    require_alpaca_error([&] { t.slew_to_coordinates(1.0, 1.0); }, AlpacaError::NotConnected);
    rig.connect();
    require_alpaca_error([&] { t.slew_to_coordinates(25.0, 0.0); }, AlpacaError::InvalidValue);
    require_alpaca_error([&] { t.slew_to_coordinates(1.0, 1.0); }, AlpacaError::NotImplemented);
    require_alpaca_error([&] { t.slew_to_target(); }, AlpacaError::NotImplemented);
    require_alpaca_error([&] { t.slew_to_alt_az(45.0, 90.0); }, AlpacaError::NotImplemented);
    CHECK_FALSE(t.get_can_slew());
    CHECK_FALSE(t.get_can_slew_alt_az());
    CHECK(rig.upstream.calls("slewtocoordinates") == 0);
    CHECK(rig.upstream.calls("slewtotarget") == 0);
    CHECK(rig.upstream.calls("slewtoaltaz") == 0);
    // The optics are the upstream's: the config-injection setters are not implemented.
    require_alpaca_error([&] { t.set_aperture_diameter(0.3); }, AlpacaError::NotImplemented);
    require_alpaca_error([&] { t.set_focal_length(2.0); }, AlpacaError::NotImplemented);
    CHECK(t.get_aperture_diameter() == 0.2);
    // A member the upstream lacks answers its own NotImplemented, unchanged.
    rig.upstream.set_put_error("findhome", 0x400, "FindHome is not implemented");
    CHECK(alpaca_error_message([&] { t.find_home(); }, AlpacaError::NotImplemented) ==
          kPrefix + "FindHome is not implemented");
    // Actions and Command* are not forwarded.
    CHECK(t.get_supported_actions().empty());
    CHECK_FALSE(t.can_action("anything"));
    require_alpaca_error([&] { (void)t.action("anything", ""); }, AlpacaError::ActionNotImplemented);
    require_alpaca_error([&] { (void)t.command_blind("x", false); }, AlpacaError::NotImplemented);
    require_alpaca_error([&] { (void)t.command_bool("x", false); }, AlpacaError::NotImplemented);
    require_alpaca_error([&] { (void)t.command_string("x", false); }, AlpacaError::NotImplemented);
    CHECK(rig.upstream.calls("action") == 0);
}

TEST_CASE("Remote Alpaca Telescope Driver - an upstream refusal passes through unchanged with its host",
          "[remotealpaca][telescope][unit]") {
    Rig rig;
    rig.connect();
    auto& t = *rig.driver;
    t.park();
    rig.poll();
    REQUIRE(t.get_at_park());
    // The upstream judges parked: its InvalidWhileParked passes through, and the link stays up.
    CHECK(alpaca_error_message([&] { t.slew_to_coordinates_async(1.0, 1.0); }, AlpacaError::InvalidWhileParked) ==
          kPrefix + "The mount is parked");
    require_alpaca_error([&] { t.abort_slew(); }, AlpacaError::InvalidWhileParked);
    require_alpaca_error([&] { t.move_axis(0, 1.0); }, AlpacaError::InvalidWhileParked);
    CHECK(t.get_connected());
    CHECK(t.get_link_fault().empty());
    CHECK_FALSE(t.get_slewing());  // a refused slew or MoveAxis wrote nothing through, before any poll
}

TEST_CASE("Remote Alpaca Telescope Driver - Connect refuses an upstream that is this server",
          "[remotealpaca][telescope][unit]") {
    Rig rig(std::chrono::seconds(1), [] { return std::vector<remote::ServerAddress>{{"0.0.0.0", kUpstreamPort}}; });
    const std::string text =
        alpaca_error_message([&] { rig.driver->set_connected(true); }, AlpacaError::DriverException);
    CHECK(text.find("is this server") != std::string::npos);
    CHECK_FALSE(rig.driver->get_connected());
    CHECK(rig.http.calls() == 0);
}

TEST_CASE("Remote Alpaca Telescope Driver - the upstream client reads TrackingRates and AxisRates arrays",
          "[remotealpaca][telescope][unit]") {
    alpacacore::test::FakeHttpClient http;
    std::string body;
    http.set_responder([&body](const alpacacore::test::FakeHttpClient::Request&) {
        return alpacacore::util::HttpResponse{200, body, {}};
    });
    remote::RemoteAlpacaClient client(http.client(), {"127.0.0.1", kUpstreamPort, "telescope", 0}, 7);
    body = R"({"Value":[0,2],"ErrorNumber":0,"ErrorMessage":""})";
    CHECK(client.get_int_list("trackingrates") == std::vector<int>{0, 2});
    body = R"({"Value":[{"Maximum":3.5,"Minimum":0.5},{"Minimum":4,"Maximum":4}],"ErrorNumber":0,"ErrorMessage":""})";
    const auto rates = client.get_rate_list("axisrates", {{"Axis", "0"}});
    REQUIRE(rates.size() == 2);
    CHECK(rates[0] == std::pair<double, double>{0.5, 3.5});
    CHECK(rates[1] == std::pair<double, double>{4.0, 4.0});
    // Not an array of the right shape: no usable reply.
    body = R"({"Value":[0,1.5],"ErrorNumber":0,"ErrorMessage":""})";
    require_alpaca_error([&] { (void)client.get_int_list("trackingrates"); }, AlpacaError::DriverException);
    body = R"({"Value":[{"Maximum":3.5}],"ErrorNumber":0,"ErrorMessage":""})";
    require_alpaca_error([&] { (void)client.get_rate_list("axisrates"); }, AlpacaError::DriverException);
}

// ── [goto-safety]: the MoveAxis cap ─────────────────────────────────────────────────────────────────────────────

TEST_CASE("Remote Alpaca Telescope MoveAxis - a move not renewed within 60 s is stopped, and Slewing raises it",
          "[remotealpaca][telescope][goto-safety]") {
    Rig rig;
    rig.connect();
    auto& t = *rig.driver;
    t.move_axis(0, 2.0);
    REQUIRE(rig.upstream.axis_moving(0));
    CHECK(t.get_slewing());
    run_to_cap(rig);
    CHECK(stop_steps_until_raised(rig, 40) >= 0);
    CHECK_FALSE(rig.upstream.axis_moving(0));
    CHECK(alpaca_error_message([&] { (void)t.get_slewing(); }, AlpacaError::DriverException) ==
          "MoveAxis ran for 60 s with no new MoveAxis; the axis was stopped");
    CHECK(t.get_connected());
    // The kept outcome ends at the next motion command; the next poll measures the mount still.
    t.move_axis(0, 0.0);
    CHECK(error_code_of([&] { (void)t.get_slewing(); }) == 0);
    rig.poll();
    CHECK_FALSE(t.get_slewing());
}

// #2856: the cap's stop ends the MoveAxis in the lease book, so a later slew no route started gets the configured
// silence interval.
TEST_CASE("Remote Alpaca Telescope MoveAxis - a cap stop ends that MoveAxis in the lease book",
          "[remotealpaca][telescope][goto-safety][move-axis-lease]") {
    Rig rig;
    rig.connect();
    auto& t = *rig.driver;
    auto& book = t.move_axis_leases();
    t.move_axis(0, 2.0);
    book.note_move_axis("client-1", 0, 2.0, std::chrono::steady_clock::now(), book.generation());
    run_to_cap(rig);
    CHECK(book.move_axis_running());
    REQUIRE(stop_steps_until_raised(rig, 40) >= 0);  // the cap's verified stop was kept
    CHECK_FALSE(book.move_axis_running());
}

TEST_CASE("Remote Alpaca Telescope MoveAxis - each new MoveAxis starts the 60 s bound again",
          "[remotealpaca][telescope][goto-safety]") {
    Rig rig;
    rig.connect();
    auto& t = *rig.driver;
    t.move_axis(0, 1.0);
    for (int s = 0; s < 40; ++s) rig.poll();
    t.move_axis(0, 1.5);  // renewed at 40 s: the first bound (60 s) passes with no stop
    for (int s = 0; s < 40; ++s) rig.poll();
    CHECK(rig.upstream.axis_moving(0));
    CHECK(error_code_of([&] { (void)t.get_slewing(); }) == 0);
    const auto puts = rig.upstream.puts();
    CHECK(std::count(puts.begin(), puts.end(), "moveaxis 0 0") == 0);
    // The second bound, 60 s after the renewal, stops it.
    for (int s = 0; s < 20; ++s) rig.poll();
    CHECK(stop_steps_until_raised(rig, 40) >= 0);
    CHECK_FALSE(rig.upstream.axis_moving(0));
}

TEST_CASE("Remote Alpaca Telescope MoveAxis - a stopped move, an AbortSlew or a Disconnect sends no cap stop",
          "[remotealpaca][telescope][goto-safety]") {
    Rig rig;
    rig.connect();
    auto& t = *rig.driver;
    t.move_axis(0, 1.0);
    t.move_axis(0, 0.0);
    t.move_axis(1, 1.0);
    t.abort_slew();
    const std::size_t from = rig.upstream.puts().size();
    run_to_cap(rig);
    for (int i = 0; i < 8; ++i) rig.poll(alpacacore::util::kStopVerifyPollInterval);
    CHECK(rig.puts_from(from).empty());
    CHECK(error_code_of([&] { (void)t.get_slewing(); }) == 0);
    // A Disconnect joins the cap of a move still running, and sends that axis's stop itself.
    t.move_axis(1, 1.0);
    const std::size_t before_disconnect = rig.upstream.puts().size();
    t.set_connected(false);
    CHECK(rig.puts_from(before_disconnect) == std::vector<std::string>{"moveaxis 1 0", "disconnect"});
    CHECK_FALSE(rig.upstream.axis_moving(1));
    rig.connect();
    const std::size_t after = rig.upstream.puts().size();
    run_to_cap(rig);
    CHECK(rig.puts_from(after).empty());
}

// #3371: a cap that fires while the client's stop is on its way queues behind it, and then has nothing to stop.
// Falsified by: remotealpaca_telescope_driver.cpp cap_hooks() send_stop without its `stop_reason() ... axis_moving`
// return (a second MoveAxis(0, 0) goes out after the client's).
TEST_CASE("Remote Alpaca Telescope MoveAxis - a cap that fires behind the client's stop sends no stop of its own",
          "[remotealpaca][telescope][goto-safety]") {
    alpacacore::test::Latch client_stop;
    std::atomic<bool> cap_waits{false};
    Rig rig;
    rig.connect();
    auto& t = *rig.driver;
    const alpacacore::test::ReleaseLatchOnExit release{client_stop};
    const alpacacore::test::MotionWorker cap;
    remote::seams_for_testing(t).move_axis_cap_spawn.set(cap.spawn());
    t.move_axis(0, 1.0);
    REQUIRE(cap.parked(rig.clock));
    remote::set_poll_paused_for_testing(t, true);
    remote::seams_for_testing(t).command.set([&] { client_stop.block(); });
    remote::seams_for_testing(t).command_waiting.set([&] { cap_waits = true; });
    const std::size_t from = rig.upstream.puts().size();
    std::thread stopper([&] { CHECK(alpacacore::test::worker_code_of([&] { t.move_axis(0, 0.0); }) == 0); });
    const bool held = client_stop.wait_entered();
    rig.clock.advance(alpacacore::util::kMaxMoveAxisDuration);
    const bool queued = alpacacore::test::wait_until([&] { return cap_waits.load(); }, kRendezvous);
    client_stop.release();
    stopper.join();
    REQUIRE(held);
    REQUIRE(queued);
    CHECK(alpacacore::test::wait_until([&] { return cap.state->exited.load(); }, kRendezvous));
    CHECK(rig.puts_from(from) == std::vector<std::string>{"moveaxis 0 0"});
}

// #3371: a renewed MoveAxis with no reply is stopped at once. The cap of the move before it is still armed, and finds
// nothing to stop at its deadline.
// Falsified by: remotealpaca_telescope_driver.cpp run_move_axis_cap() without `if (!axis_moving(axis)) return;`
// (Slewing raises "MoveAxis ran for 60 s" for a move that was stopped long before).
TEST_CASE("Remote Alpaca Telescope MoveAxis - the cap of a move whose failed renewal was stopped raises nothing",
          "[remotealpaca][telescope][goto-safety]") {
    Rig rig;
    rig.connect();
    auto& t = *rig.driver;
    t.move_axis(0, 1.0);
    REQUIRE(rig.clock.wait_for_waiters(2, kRendezvous));  // the poll and the cap
    const std::size_t from = rig.upstream.puts().size();
    rig.http.fail_next(1);
    CHECK(error_code_of([&] { t.move_axis(0, 2.0); }) != 0);
    REQUIRE(rig.puts_from(from) == std::vector<std::string>{"moveaxis 0 0"});
    run_to_cap(rig);
    for (int i = 0; i < 16; ++i) rig.poll(alpacacore::util::kStopVerifyPollInterval);  // past the verify budget
    CHECK(error_code_of([&] { (void)t.get_slewing(); }) == 0);
    CHECK(rig.puts_from(from).size() == 1);
}

// Only a stop the upstream took cancels a cap: a MoveAxis(axis, 0) or an AbortSlew with no usable reply leaves the
// axis's cap armed, so it still stops the move at its deadline.
TEST_CASE("Remote Alpaca Telescope MoveAxis - a stop or AbortSlew with no reply keeps the cap, which still fires",
          "[remotealpaca][telescope][goto-safety]") {
    for (const bool abort : {false, true}) {
        INFO((abort ? "AbortSlew" : "MoveAxis(0, 0)"));
        Rig rig;
        std::atomic<bool> stops_silent{false};
        rig.http.set_responder([&](const alpacacore::test::FakeHttpClient::Request& request) {
            const bool stop = request.method == "PUT" && (request.url.find("/abortslew") != std::string::npos ||
                                                          (request.url.find("/moveaxis") != std::string::npos &&
                                                           request.form_body.find("Rate=0&") != std::string::npos));
            if (stops_silent.load() && stop) return alpacacore::util::HttpResponse{500, "", {}};
            return rig.upstream.answer(request);
        });
        rig.connect();
        auto& t = *rig.driver;
        t.move_axis(0, 1.0);
        stops_silent.store(true);
        require_alpaca_error([&] { abort ? t.abort_slew() : t.move_axis(0, 0.0); }, AlpacaError::DriverException);
        REQUIRE(rig.upstream.axis_moving(0));  // the upstream never heard the stop
        stops_silent.store(false);
        run_to_cap(rig);
        CHECK(stop_steps_until_raised(rig, 40) >= 0);
        CHECK_FALSE(rig.upstream.axis_moving(0));
    }
}

// Falsified by: remotealpaca_telescope_driver.cpp:606 `cap->cancel()` removed (the pre-abort cap is left in place by
// the refused start, and stops the axis at its deadline).
TEST_CASE("Remote Alpaca Telescope MoveAxis - an AbortSlew cancels the cap so a later refused cap start leaves none",
          "[remotealpaca][telescope][goto-safety]") {
    int spawns = 0;
    Rig rig;
    rig.connect();
    auto& t = *rig.driver;
    remote::seams_for_testing(t).move_axis_cap_spawn.set([&spawns](std::function<void()> f) -> std::thread {
        if (spawns++ == 0) return std::thread(std::move(f));
        throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
    });
    t.move_axis(1, 1.0);
    t.abort_slew();
    require_alpaca_error([&] { t.move_axis(1, 1.0); }, AlpacaError::DriverException);
    const std::size_t from = rig.upstream.puts().size();
    run_to_cap(rig);
    for (int i = 0; i < 8; ++i) rig.poll(alpacacore::util::kStopVerifyPollInterval);
    CHECK(rig.puts_from(from).empty());
    CHECK(error_code_of([&] { (void)t.get_slewing(); }) == 0);
}

// Falsified by: remotealpaca_telescope_driver.cpp:608 `driver_motion_ = false` replaced with true (the loss then owes
// a second abortslew).
TEST_CASE("Remote Alpaca Telescope link loss - a loss after an AbortSlew and before any poll owes no relink stop",
          "[remotealpaca][telescope][goto-safety]") {
    Rig rig;
    rig.upstream.hold_motion(true);
    rig.connect();
    rig.driver->slew_to_coordinates_async(10.0, 10.0);
    rig.driver->abort_slew();
    rig.lose();
    rig.connect();
    CHECK(rig.upstream.calls("abortslew") == 1);
}

// Falsified by: remotealpaca_telescope_driver.cpp:610 `motion_error_.clear()` removed (Slewing keeps the cap's
// DriverException).
TEST_CASE("Remote Alpaca Telescope MoveAxis - an AbortSlew after a cap fired ends the kept outcome",
          "[remotealpaca][telescope][goto-safety]") {
    Rig rig;
    rig.connect();
    auto& t = *rig.driver;
    t.move_axis(0, 2.0);
    run_to_cap(rig);
    REQUIRE(stop_steps_until_raised(rig, 40) >= 0);
    t.abort_slew();
    CHECK(error_code_of([&] { (void)t.get_slewing(); }) == 0);
}

// Falsified by: remotealpaca_telescope_driver.cpp:1060 started_motion's `motion_error_.clear()` removed (also :1059
// its whole with_state removed): a slew after a cap fired still raises the cap's outcome from Slewing.
TEST_CASE("Remote Alpaca Telescope MoveAxis - a slew after a cap fired ends the kept outcome",
          "[remotealpaca][telescope][goto-safety]") {
    Rig rig;
    rig.connect();
    auto& t = *rig.driver;
    t.move_axis(0, 2.0);
    run_to_cap(rig);
    REQUIRE(stop_steps_until_raised(rig, 40) >= 0);
    t.slew_to_coordinates_async(1.0, 2.0);
    CHECK(error_code_of([&] { (void)t.get_slewing(); }) == 0);
    CHECK(t.get_slewing());
}

// Falsified by: remotealpaca_telescope_driver.cpp:629 `move_axis_cap_[index]->cancel()` removed (the first cap is left
// in place by the refused start, and stops the axis at its deadline).
TEST_CASE("Remote Alpaca Telescope MoveAxis - a MoveAxis stop cancels the cap so a later refused cap start leaves none",
          "[remotealpaca][telescope][goto-safety]") {
    int spawns = 0;
    Rig rig;
    rig.connect();
    auto& t = *rig.driver;
    remote::seams_for_testing(t).move_axis_cap_spawn.set([&spawns](std::function<void()> f) -> std::thread {
        if (spawns++ == 0) return std::thread(std::move(f));
        throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
    });
    t.move_axis(0, 1.0);
    t.move_axis(0, 0.0);
    require_alpaca_error([&] { t.move_axis(0, 1.0); }, AlpacaError::DriverException);
    const std::size_t from = rig.upstream.puts().size();
    run_to_cap(rig);
    for (int i = 0; i < 8; ++i) rig.poll(alpacacore::util::kStopVerifyPollInterval);
    CHECK(rig.puts_from(from).empty());
    CHECK(error_code_of([&] { (void)t.get_slewing(); }) == 0);
}

// Falsified by: remotealpaca_telescope_driver.cpp end_jog()'s `end_jog_locked(axis)` or move_axis()'s
// `if (stopped) end_jog_locked(axis)` removed (the Disconnect sends a second stop).
TEST_CASE("Remote Alpaca Telescope Disconnect - an axis already stopped gets no stop at Disconnect",
          "[remotealpaca][telescope][goto-safety]") {
    Rig rig;
    std::atomic<bool> lose_reply{false};
    rig.http.set_responder([&](const alpacacore::test::FakeHttpClient::Request& request) {
        const bool move = request.method == "PUT" && request.url.find("/moveaxis") != std::string::npos &&
                          request.form_body.find("Rate=0&") == std::string::npos;
        auto reply = rig.upstream.answer(request);  // the upstream acts on it
        if (lose_reply.load() && move) return alpacacore::util::HttpResponse{500, "", {}};
        return reply;
    });
    rig.connect();
    auto& t = *rig.driver;
    SECTION("MoveAxis(0, 0)") {
        t.move_axis(0, 1.0);
        t.move_axis(0, 0.0);
    }
    SECTION("a MoveAxis with no reply whose stop the upstream answered") {
        lose_reply.store(true);
        require_alpaca_error([&] { t.move_axis(0, 1.5); }, AlpacaError::DriverException);
        lose_reply.store(false);
        REQUIRE(rig.upstream.puts().back() == "moveaxis 0 0");
    }
    // Falsified by: remotealpaca_telescope_driver.cpp keep_cap_outcome()'s `if (verified) end_jog_locked(axis)` removed
    // (the Disconnect stops the axis the cap already stopped again).
    SECTION("a cap that kept its outcome") {
        t.move_axis(0, 2.0);
        run_to_cap(rig);
        REQUIRE(stop_steps_until_raised(rig, 40) >= 0);
    }
    REQUIRE_FALSE(rig.upstream.axis_moving(0));
    const std::size_t before = rig.upstream.puts().size();
    t.set_connected(false);
    CHECK(rig.puts_from(before) == std::vector<std::string>{"disconnect"});
}

TEST_CASE("Remote Alpaca Telescope Disconnect - a jog still running is stopped, and a stop with no reply is owed",
          "[remotealpaca][telescope][goto-safety]") {
    SECTION("the upstream takes the stop") {
        Rig rig;
        rig.connect();
        rig.driver->move_axis(0, 2.0);
        rig.driver->set_connected(false);
        CHECK_FALSE(rig.upstream.axis_moving(0));
        const auto puts = rig.upstream.puts();
        CHECK(std::count(puts.begin(), puts.end(), "moveaxis 0 0") == 1);
        CHECK(std::count(puts.begin(), puts.end(), "moveaxis 1 0") == 0);  // axis 1 was not this server's
    }
    SECTION("the stop gets no reply: the next Connect sends the relink stop") {
        Rig rig;
        std::atomic<bool> stops_silent{false};
        rig.http.set_responder([&](const alpacacore::test::FakeHttpClient::Request& request) {
            if (stops_silent.load() && request.method == "PUT" && request.url.find("/moveaxis") != std::string::npos) {
                return alpacacore::util::HttpResponse{500, "", {}};
            }
            return rig.upstream.answer(request);
        });
        rig.connect();
        rig.driver->move_axis(0, 2.0);
        stops_silent.store(true);
        rig.driver->set_connected(false);
        REQUIRE(rig.upstream.axis_moving(0));
        stops_silent.store(false);
        rig.connect();
        CHECK(rig.upstream.calls("abortslew") == 1);
        CHECK_FALSE(rig.upstream.axis_moving(0));
    }
}

// #4013: a device removal and a service shutdown reach the driver only through its destructor, which stops each axis
// this server's MoveAxis still runs.
TEST_CASE("Remote Alpaca Telescope removal - each axis a MoveAxis still runs is stopped once",
          "[remotealpaca][telescope][goto-safety]") {
    Rig rig;
    rig.connect();
    rig.driver->move_axis(0, 2.0);
    rig.driver->move_axis(1, -1.0);
    SECTION("the link is healthy") {}
    SECTION("the link is faulted: the stops still go out") { rig.fault(); }
    const std::size_t before = rig.upstream.puts().size();
    rig.driver.reset();
    CHECK(rig.puts_from(before) == std::vector<std::string>{"moveaxis 0 0", "moveaxis 1 0"});
    CHECK_FALSE(rig.upstream.axis_moving(0));
    CHECK_FALSE(rig.upstream.axis_moving(1));
}

TEST_CASE("Remote Alpaca Telescope removal - a mount this server does not jog gets no stop",
          "[remotealpaca][telescope][goto-safety]") {
    Rig rig;
    rig.upstream.hold_motion(true);
    rig.connect();
    auto& t = *rig.driver;
    t.move_axis(0, 1.0);
    bool slewing = false;
    SECTION("the jog was stopped") { t.move_axis(0, 0.0); }
    SECTION("a GoTo replaced the jog: it runs on") {
        t.slew_to_coordinates_async(10.0, 10.0);
        slewing = true;
    }
    SECTION("the link is lost: nothing answers there") { rig.lose(); }
    const int calls = rig.http.calls();
    rig.driver.reset();
    CHECK(rig.http.calls() == calls);
    if (slewing) {
        rig.upstream.finish_motion();
        const auto reply = rig.upstream.answer(
            {"GET", "http://127.0.0.1:11111/api/v1/telescope/0/rightascension", {}, kRendezvous, {}, 0, {}, {}});
        CHECK(reply.body.find("\"Value\":10.0") != std::string::npos);  // the slew landed on its target
    }
}

// No Connect follows a removal, so a stop with no reply is sent again there and then, and a silent upstream holds the
// destructor for a bounded time only: the sum of the timeouts of the calls it makes.
TEST_CASE("Remote Alpaca Telescope removal - a stop with no reply is sent again a bounded number of times",
          "[remotealpaca][telescope][goto-safety]") {
    Rig rig;
    std::atomic<int> silent{0};  // the next calls that get no reply
    rig.http.set_responder([&](const alpacacore::test::FakeHttpClient::Request& request) {
        if (silent.load() > 0) {
            --silent;
            throw alpacacore::AlpacaException("scripted timeout", AlpacaError::DriverException);
        }
        return rig.upstream.answer(request);
    });
    rig.connect();
    rig.driver->move_axis(0, 2.0);
    rig.driver->move_axis(1, 2.0);
    const std::size_t before = rig.http.requests().size();
    SECTION("one lost stop") {
        silent = 1;
        rig.driver.reset();
        CHECK_FALSE(rig.upstream.axis_moving(0));
        CHECK_FALSE(rig.upstream.axis_moving(1));
        CHECK(rig.http.requests().size() == before + 3);
    }
    SECTION("a silent upstream") {
        silent = 1000;
        rig.driver.reset();
        const auto requests = rig.http.requests();
        std::vector<char> axes;
        std::chrono::milliseconds waited{0};
        for (std::size_t i = before; i < requests.size(); ++i) {
            CHECK(requests[i].method == "PUT");
            axes.push_back(requests[i].form_body.at(std::string_view("Axis=").size()));
            waited += requests[i].timeout;
        }
        CHECK(axes == std::vector<char>{'0', '0', '0', '1'});  // every axis is asked, the second one once
        CHECK(waited == std::chrono::seconds(8));
    }
}

// #3905: a command that replaces a jog stops it first, so that nothing that ends the jog later (its cap, a Disconnect,
// a removal) sends a stop during the new motion.
TEST_CASE("Remote Alpaca Telescope MoveAxis - a command that replaces it stops it first and ends its cap",
          "[remotealpaca][telescope][goto-safety]") {
    using Command = std::pair<const char*, std::function<void(TelescopeDriver&)>>;
    const std::vector<Command> commands = {
        {"slewtocoordinatesasync", [](TelescopeDriver& t) { t.slew_to_coordinates_async(10.0, 10.0); }},
        {"slewtotargetasync", [](TelescopeDriver& t) { t.slew_to_target_async(); }},
        {"slewtoaltazasync", [](TelescopeDriver& t) { t.slew_to_alt_az_async(50.0, 90.0); }},
        {"park", [](TelescopeDriver& t) { t.park(); }},
        {"findhome", [](TelescopeDriver& t) { t.find_home(); }},
        {"sideofpier", [](TelescopeDriver& t) { t.set_side_of_pier(1); }},
    };
    for (const auto& [member, send] : commands) {
        INFO(member);
        Rig rig;
        std::atomic<bool> stops_silent{false};
        rig.http.set_responder([&](const alpacacore::test::FakeHttpClient::Request& request) {
            if (stops_silent.load() && request.url.find("/moveaxis") != std::string::npos) {
                return alpacacore::util::HttpResponse{500, "", {}};
            }
            return rig.upstream.answer(request);
        });
        rig.upstream.hold_motion(true);
        rig.connect();
        auto& t = *rig.driver;
        t.set_target_right_ascension(10.0);
        t.set_target_declination(10.0);
        t.move_axis(1, 1.0);
        // The stop gets no reply: the command fails and sends nothing, and the jog stays this server's, with its cap.
        const std::size_t from = rig.upstream.puts().size();
        stops_silent = true;
        require_alpaca_error([&] { send(t); }, AlpacaError::DriverException);
        stops_silent = false;
        CHECK(rig.puts_from(from).empty());
        REQUIRE(rig.upstream.axis_moving(1));
        REQUIRE(rig.clock.wait_for_waiters(2, kRendezvous));  // the poll and the cap
        send(t);
        CHECK(rig.puts_from(from) == std::vector<std::string>{"moveaxis 1 0", member});
        CHECK_FALSE(rig.upstream.axis_moving(1));
        run_to_cap(rig);
        t.set_connected(false);
        CHECK(rig.puts_from(from) == std::vector<std::string>{"moveaxis 1 0", member, "disconnect"});
    }
}

// The upstream's answer to MoveAxis(axis, 0) and, with `aborts`, AbortSlew: taken, no usable reply, an error answer, or
// a plain answer to a stop that the mount ignores (counted in `ignored`). The mount hears only a stop that is taken.
// With `lose_frames` the frame's first GET gets no usable reply. Every other call is the script's.
struct StopFaults {
    enum class Mode : std::uint8_t { Taken, NoReply, Refused, Ignored };
    std::atomic<Mode> mode{Mode::Taken};
    std::atomic<bool> aborts{false};
    std::atomic<bool> lose_frames{false};
    std::atomic<int> ignored{0};

    void install(Rig& rig) {
        rig.http.set_responder([this, &rig](const alpacacore::test::FakeHttpClient::Request& request) {
            const bool stop =
                request.method == "PUT" && ((request.url.find("/moveaxis") != std::string::npos &&
                                             request.form_body.find("Rate=0&") != std::string::npos) ||
                                            (aborts.load() && request.url.find("/abortslew") != std::string::npos));
            if (stop && mode.load() == Mode::Ignored) {
                ++ignored;
                return alpacacore::util::HttpResponse{200, R"({"ErrorNumber":0,"ErrorMessage":""})", {}};
            }
            if (stop && mode.load() == Mode::NoReply) return alpacacore::util::HttpResponse{500, "", {}};
            if (stop && mode.load() == Mode::Refused) {
                return alpacacore::util::HttpResponse{200, R"({"ErrorNumber":1035,"ErrorMessage":"stop refused"})", {}};
            }
            if (lose_frames.load() && request.url.find("/rightascension?") != std::string::npos) {
                return alpacacore::util::HttpResponse{500, "", {}};
            }
            return rig.upstream.answer(request);
        });
    }
};

// #4013, #3905: a cap whose stop was not confirmed keeps the axis this server's, in the driver and in the lease book,
// and stores only the error. So everything that ends the jog later still sends its stop.
TEST_CASE("Remote Alpaca Telescope MoveAxis - an axis whose cap stop failed stays this server's until a stop is taken",
          "[remotealpaca][telescope][goto-safety][move-axis-lease]") {
    StopFaults stops;
    Rig rig;
    stops.install(rig);
    rig.upstream.hold_motion(true);
    rig.connect();
    auto& t = *rig.driver;
    auto& book = t.move_axis_leases();
    t.move_axis(0, 2.0);
    book.note_move_axis("client-1", 0, 2.0, std::chrono::steady_clock::now(), book.generation());
    stops.mode = StopFaults::Mode::NoReply;
    run_to_cap(rig);
    REQUIRE(stop_steps_until_raised(rig, 40) >= 0);
    REQUIRE(alpaca_error_message([&] { (void)t.get_slewing(); }, AlpacaError::DriverException) ==
            alpacacore::util::kStopNotVerifiedText);
    CHECK(book.move_axis_running());
    REQUIRE(rig.upstream.axis_moving(0));
    stops.mode = StopFaults::Mode::Taken;
    const std::size_t from = rig.upstream.puts().size();
    using Puts = std::vector<std::string>;

    SECTION("removal") {
        rig.driver.reset();
        CHECK(rig.puts_from(from) == Puts{"moveaxis 0 0"});
        CHECK_FALSE(rig.upstream.axis_moving(0));
    }
    SECTION("Disconnect") {
        t.set_connected(false);
        CHECK(rig.puts_from(from) == Puts{"moveaxis 0 0", "disconnect"});
        CHECK_FALSE(rig.upstream.axis_moving(0));
    }
    SECTION("a GoTo") {
        t.slew_to_coordinates_async(10.0, 10.0);
        CHECK(rig.puts_from(from) == Puts{"moveaxis 0 0", "slewtocoordinatesasync"});
        CHECK_FALSE(rig.upstream.axis_moving(0));
        CHECK(t.get_slewing());
        CHECK_FALSE(book.move_axis_running());
        rig.driver.reset();  // the GoTo runs on
        CHECK(rig.puts_from(from).size() == 2);
    }
    SECTION("MoveAxis(0, 0)") {
        t.move_axis(0, 0.0);
        rig.poll();
        CHECK_FALSE(t.get_slewing());
        CHECK_FALSE(book.move_axis_running());
        t.set_connected(false);
        CHECK(rig.puts_from(from) == Puts{"moveaxis 0 0", "disconnect"});
    }
    SECTION("AbortSlew") {
        t.abort_slew();
        rig.poll();
        CHECK_FALSE(t.get_slewing());
        CHECK_FALSE(book.move_axis_running());
        t.set_connected(false);
        CHECK(rig.puts_from(from) == Puts{"abortslew", "disconnect"});
    }
    SECTION("a new MoveAxis is capped again") {
        t.move_axis(0, 1.0);
        CHECK(t.get_slewing());
        run_to_cap(rig);
        CHECK(stop_steps_until_raised(rig, 40) >= 0);
        CHECK(rig.puts_from(from) == Puts{"moveaxis 0 1", "moveaxis 0 0"});
        CHECK_FALSE(rig.upstream.axis_moving(0));
        CHECK_FALSE(book.move_axis_running());
    }
    SECTION("a link lost after a poll read Slewing false: the reconnect stops the axis") {
        rig.upstream.set("slewing", "false");  // the upstream does not count the jog as a slew
        rig.poll();
        rig.lose();
        rig.connect();
        CHECK(rig.puts_from(from) == Puts{"connect", "abortslew", "moveaxis 0 0", "moveaxis 1 0"});
        CHECK_FALSE(rig.upstream.axis_moving(0));
        CHECK_FALSE(book.move_axis_running());
    }
    SECTION("a stop that fails again changes nothing") {
        stops.aborts = true;
        for (const auto mode : {StopFaults::Mode::NoReply, StopFaults::Mode::Refused}) {
            stops.mode = mode;
            CHECK(error_code_of([&] { t.move_axis(0, 0.0); }) != 0);
            CHECK(error_code_of([&] { t.abort_slew(); }) != 0);
            CHECK(error_code_of([&] { t.slew_to_coordinates_async(10.0, 10.0); }) != 0);
        }
        CHECK(rig.puts_from(from).empty());
        CHECK(book.move_axis_running());
        require_alpaca_error([&] { (void)t.get_slewing(); }, AlpacaError::DriverException);
        stops.mode = StopFaults::Mode::Taken;
        rig.driver.reset();
        CHECK(rig.puts_from(from) == Puts{"moveaxis 0 0"});
    }
}

// An upstream may refuse the stop of an axis that no longer moves. The command that replaces the jog then goes out when
// the mount reports no motion, so it does not fail for ever; the jog ends only when the upstream takes that command.
TEST_CASE("Remote Alpaca Telescope MoveAxis - a refused stop fails the command that replaces it only while it moves",
          "[remotealpaca][telescope][goto-safety]") {
    StopFaults stops;
    Rig rig;
    stops.install(rig);
    rig.upstream.hold_motion(true);
    rig.connect();
    auto& t = *rig.driver;
    t.move_axis(0, 1.0);
    REQUIRE(rig.clock.wait_for_waiters(2, kRendezvous));  // the poll and the cap
    stops.mode = StopFaults::Mode::Refused;
    const std::size_t from = rig.upstream.puts().size();
    using Puts = std::vector<std::string>;
    const auto go = [&] { t.slew_to_coordinates_async(10.0, 10.0); };
    CHECK(alpaca_error_message(go, 1035) == kPrefix + "stop refused");
    rig.upstream.set_error("slewing", 0x500, "Slewing unavailable");  // unknown is not at rest
    CHECK(alpaca_error_message(go, 1035) == kPrefix + "stop refused");
    CHECK(rig.puts_from(from).empty());
    rig.upstream.set("slewing", "false");
    SECTION("the upstream takes the command: the jog and its cap end") {
        go();
        CHECK(rig.puts_from(from) == Puts{"slewtocoordinatesasync"});
        stops.mode = StopFaults::Mode::Taken;
        run_to_cap(rig);
        rig.driver.reset();
        CHECK(rig.puts_from(from) == Puts{"slewtocoordinatesasync"});
    }
    SECTION("the upstream refuses the command: the axis stays this server's") {
        rig.upstream.set_put_error("slewtocoordinatesasync", 0x40B, "slew refused");
        CHECK(alpaca_error_message(go, AlpacaError::InvalidOperation) == kPrefix + "slew refused");
        stops.mode = StopFaults::Mode::Taken;
        rig.driver.reset();
        CHECK(rig.puts_from(from) == Puts{"slewtocoordinatesasync", "moveaxis 0 0"});
    }
}

// A MoveAxis with no reply may have started the axis. Its immediate stop ends the jog only when the upstream takes it.
TEST_CASE("Remote Alpaca Telescope motion - a MoveAxis with no reply whose stop is refused is still capped",
          "[remotealpaca][telescope][goto-safety][move-axis-lease]") {
    std::atomic<bool> lose_move{false};
    std::atomic<bool> refuse_stop{false};
    Rig rig;
    rig.http.set_responder([&](const alpacacore::test::FakeHttpClient::Request& request) {
        const bool axis = request.method == "PUT" && request.url.find("/moveaxis") != std::string::npos;
        const bool stop = axis && request.form_body.find("Rate=0&") != std::string::npos;
        if (stop && refuse_stop.load()) {
            return alpacacore::util::HttpResponse{200, R"({"ErrorNumber":1035,"ErrorMessage":"stop refused"})", {}};
        }
        auto reply = rig.upstream.answer(request);  // the upstream acts on the move, and its reply is lost
        if (axis && !stop && lose_move.load()) return alpacacore::util::HttpResponse{500, "", {}};
        return reply;
    });
    rig.connect();
    auto& t = *rig.driver;
    auto& book = t.move_axis_leases();
    t.move_axis(0, 1.0);
    book.note_move_axis("client-1", 0, 1.0, std::chrono::steady_clock::now(), book.generation());
    lose_move = true;
    SECTION("refused: the axis stays this server's, and the cap stops it") {
        refuse_stop = true;
        require_alpaca_error([&] { t.move_axis(0, 1.5); }, AlpacaError::DriverException);
        refuse_stop = false;
        CHECK(book.move_axis_running());
        REQUIRE(rig.upstream.axis_moving(0));
        run_to_cap(rig);
        CHECK(stop_steps_until_raised(rig, 40) >= 0);
    }
    SECTION("taken: the axis is stopped, and its lease entry ends") {
        require_alpaca_error([&] { t.move_axis(0, 1.5); }, AlpacaError::DriverException);
    }
    CHECK_FALSE(rig.upstream.axis_moving(0));
    CHECK_FALSE(book.move_axis_running());
}

TEST_CASE("Remote Alpaca Telescope MoveAxis - the emergency stop of a cap that cannot start ends the jog only if taken",
          "[remotealpaca][telescope][goto-safety][move-axis-lease]") {
    StopFaults stops;
    Rig rig;
    stops.install(rig);
    rig.connect();
    auto& t = *rig.driver;
    auto& book = t.move_axis_leases();
    t.move_axis(0, 1.0);
    book.note_move_axis("client-1", 0, 1.0, std::chrono::steady_clock::now(), book.generation());
    remote::seams_for_testing(t).move_axis_cap_spawn.set(
        [](const std::function<void()>&) -> std::thread { throw std::runtime_error("cap worker unavailable"); });
    SECTION("taken") {
        require_alpaca_error([&] { t.move_axis(0, 2.0); }, AlpacaError::DriverException);
        CHECK_FALSE(book.move_axis_running());
        const std::size_t from = rig.upstream.puts().size();
        rig.driver.reset();
        CHECK(rig.puts_from(from).empty());
    }
    SECTION("no reply or refused") {
        stops.mode = GENERATE(StopFaults::Mode::NoReply, StopFaults::Mode::Refused);
        require_alpaca_error([&] { t.move_axis(0, 2.0); }, AlpacaError::DriverException);
        CHECK(book.move_axis_running());
        REQUIRE(rig.upstream.axis_moving(0));
        stops.mode = StopFaults::Mode::Taken;
        const std::size_t from = rig.upstream.puts().size();
        rig.driver.reset();
        CHECK(rig.puts_from(from) == std::vector<std::string>{"moveaxis 0 0"});
        CHECK_FALSE(rig.upstream.axis_moving(0));
    }
}

// The relink stop counts as sent when the upstream answers it, an error answer included. An axis whose stops were all
// refused may still run, so it is this server's in the new session too.
TEST_CASE("Remote Alpaca Telescope link loss - an axis whose relink stops are refused stays this server's",
          "[remotealpaca][telescope][goto-safety]") {
    const int axis = GENERATE(0, 1);
    CAPTURE(axis);
    StopFaults stops;
    Rig rig;
    stops.install(rig);
    rig.connect();
    rig.driver->move_axis(axis, 2.0);
    rig.lose();
    stops.mode = StopFaults::Mode::Refused;
    SECTION("AbortSlew and MoveAxis(axis, 0) refused: the removal stops that axis") {
        stops.aborts = true;
        rig.connect();
        REQUIRE(rig.upstream.axis_moving(axis));
        stops.mode = StopFaults::Mode::Taken;
        const std::size_t from = rig.upstream.puts().size();
        rig.driver.reset();
        CHECK(rig.puts_from(from) == std::vector<std::string>{"moveaxis " + std::to_string(axis) + " 0"});
    }
    SECTION("AbortSlew taken: it stopped every axis") {
        rig.connect();
        stops.mode = StopFaults::Mode::Taken;
        const std::size_t from = rig.upstream.puts().size();
        rig.driver.reset();
        CHECK(rig.puts_from(from).empty());
    }
    CHECK_FALSE(rig.upstream.axis_moving(axis));
}

// #4022: the axis of the test above has the normal MoveAxis limit in the new session.
TEST_CASE("Remote Alpaca Telescope link loss - an axis whose relink stops are refused is stopped at the MoveAxis limit",
          "[remotealpaca][telescope][goto-safety][move-axis-lease]") {
    const int axis = GENERATE(0, 1);
    CAPTURE(axis);
    StopFaults stops;
    Rig rig;
    stops.install(rig);
    rig.upstream.hold_motion(true);
    rig.connect();
    auto& t = *rig.driver;
    auto& book = t.move_axis_leases();
    t.move_axis(axis, 2.0);
    book.note_move_axis("client-1", axis, 2.0, std::chrono::steady_clock::now(), book.generation());
    rig.lose();
    stops.mode = StopFaults::Mode::Refused;
    stops.aborts = true;
    using Puts = std::vector<std::string>;
    const Puts relink{"connect", "abortslew", "moveaxis 0 0", "moveaxis 1 0"};

    SECTION("the limit's stop goes out, for that axis only") {
        rig.connect();
        CHECK(t.get_slewing());
        CHECK(book.move_axis_running());
        stops.mode = StopFaults::Mode::Taken;
        const std::size_t from = rig.upstream.puts().size();
        run_to_cap(rig);
        CHECK(stop_steps_until_raised(rig, 40) >= 0);
        CHECK(rig.puts_from(from) == Puts{"moveaxis " + std::to_string(axis) + " 0"});
        CHECK_FALSE(book.move_axis_running());
    }
    SECTION("a limit that cannot start fails the Connect, and the next one sends the stops again") {
        auto& spawn = remote::seams_for_testing(t).move_axis_cap_spawn;
        spawn.set(
            [](const std::function<void()>&) -> std::thread { throw std::runtime_error("cap worker unavailable"); });
        require_alpaca_error([&] { t.set_connected(true); }, AlpacaError::DriverException);
        CHECK_FALSE(t.get_connected());
        spawn.set({});
        stops.mode = StopFaults::Mode::Taken;
        const std::size_t from = rig.upstream.puts().size();
        rig.connect();
        CHECK(rig.puts_from(from) == relink);
        CHECK_FALSE(book.move_axis_running());
    }
    SECTION("a Connect that fails after the refused stops: the next one sends them again") {
        stops.lose_frames = true;
        require_alpaca_error([&] { t.set_connected(true); }, AlpacaError::DriverException);
        CHECK_FALSE(t.get_connected());
        stops.lose_frames = false;
        stops.mode = StopFaults::Mode::Taken;
        const std::size_t from = rig.upstream.puts().size();
        rig.connect();
        CHECK(rig.puts_from(from) == relink);
        CHECK_FALSE(book.move_axis_running());
    }
    CHECK_FALSE(rig.upstream.axis_moving(axis));
}

// Another client of the upstream stops the mount and parks it. A parked upstream refuses every stop (0x408).
void park_by_another_client(Rig& rig) {
    for (const std::string member : {"abortslew", "park"}) {
        alpacacore::test::FakeHttpClient::Request other;
        other.method = "PUT";
        other.url = "http://127.0.0.1:11111/api/v1/telescope/0/" + member;
        other.form_body = "ClientID=9&ClientTransactionID=1";
        (void)rig.upstream.answer(other);
    }
}

// #4022: a parked mount runs no MoveAxis, so the stops it refuses at the reconnect leave no jog, no limit and no error.
TEST_CASE("Remote Alpaca Telescope link loss - a mount found parked at the reconnect has no jog left to stop",
          "[remotealpaca][telescope][goto-safety][move-axis-lease]") {
    Rig rig;
    rig.connect();
    auto& t = *rig.driver;
    auto& book = t.move_axis_leases();
    t.move_axis(1, 2.0);
    book.note_move_axis("client-1", 1, 2.0, std::chrono::steady_clock::now(), book.generation());
    rig.lose();
    park_by_another_client(rig);
    using Puts = std::vector<std::string>;
    std::size_t from = rig.upstream.puts().size();

    SECTION("AtPark reads true") {
        rig.connect();
        CHECK(rig.puts_from(from) == Puts{"connect", "abortslew", "moveaxis 0 0", "moveaxis 1 0"});
        CHECK_FALSE(book.move_axis_running());
        t.unpark();
        from = rig.upstream.puts().size();
        run_to_cap(rig);
        CHECK(stop_steps_until_raised(rig, 40) == -1);
        CHECK(rig.puts_from(from).empty());
    }
    SECTION("AtPark answers an error: the axis has the limit, whose stop then finds the mount parked") {
        rig.upstream.set_error("atpark", 0x500, "AtPark unavailable");
        rig.connect();
        CHECK(book.move_axis_running());
        rig.upstream.set("atpark", "true");
        from = rig.upstream.puts().size();
        run_to_cap(rig);
        CHECK(stop_steps_until_raised(rig, 40) == -1);
        CHECK(rig.puts_from(from) == Puts{"moveaxis 1 0"});
        CHECK_FALSE(book.move_axis_running());
    }
    CHECK_FALSE(t.get_slewing());
    from = rig.upstream.puts().size();
    rig.driver.reset();
    CHECK(rig.puts_from(from).empty());
}

// #4022: the same in a session with no lost link.
TEST_CASE("Remote Alpaca Telescope MoveAxis - a refused cap stop raises an error only while the mount is not parked",
          "[remotealpaca][telescope][goto-safety][move-axis-lease]") {
    StopFaults stops;
    Rig rig;
    stops.install(rig);
    rig.connect();
    auto& t = *rig.driver;
    auto& book = t.move_axis_leases();
    t.move_axis(0, 2.0);
    book.note_move_axis("client-1", 0, 2.0, std::chrono::steady_clock::now(), book.generation());
    SECTION("another client parked the mount: the jog ends with no error") {
        park_by_another_client(rig);
        const std::size_t from = rig.upstream.puts().size();
        run_to_cap(rig);
        CHECK(stop_steps_until_raised(rig, 40) == -1);
        CHECK_FALSE(t.get_slewing());
        CHECK_FALSE(book.move_axis_running());
        rig.driver.reset();
        CHECK(rig.puts_from(from) == std::vector<std::string>{"moveaxis 0 0"});
    }
    SECTION("not parked: the axis may still run") {
        stops.mode = StopFaults::Mode::Refused;
        run_to_cap(rig);
        CHECK(stop_steps_until_raised(rig, 40) >= 0);
        CHECK(alpaca_error_message([&] { (void)t.get_slewing(); }, AlpacaError::DriverException) ==
              alpacacore::util::kStopNotVerifiedText);
        CHECK(book.move_axis_running());
        CHECK(rig.upstream.axis_moving(0));
    }
}

// #4022: as the relink stop, a Disconnect's stop that the upstream took ends the jog, also when the stop of another
// axis gets no reply and a relink stop is owed.
TEST_CASE("Remote Alpaca Telescope Disconnect - an axis its stop ended is no jog after the next refused stops",
          "[remotealpaca][telescope][goto-safety]") {
    std::atomic<bool> lose_axis_1{false};
    std::atomic<bool> refuse_stops{false};
    Rig rig;
    rig.http.set_responder([&](const alpacacore::test::FakeHttpClient::Request& request) {
        const bool axis = request.method == "PUT" && request.url.find("/moveaxis") != std::string::npos;
        const bool abort = request.method == "PUT" && request.url.find("/abortslew") != std::string::npos;
        if (lose_axis_1.load() && axis && request.form_body.find("Axis=1&") != std::string::npos) {
            return alpacacore::util::HttpResponse{500, "", {}};
        }
        if (refuse_stops.load() && (axis || abort)) {
            return alpacacore::util::HttpResponse{200, R"({"ErrorNumber":1035,"ErrorMessage":"stop refused"})", {}};
        }
        return rig.upstream.answer(request);
    });
    rig.connect();
    rig.driver->move_axis(0, 2.0);
    rig.driver->move_axis(1, 2.0);
    lose_axis_1 = true;
    rig.driver->set_connected(false);
    REQUIRE_FALSE(rig.upstream.axis_moving(0));
    REQUIRE(rig.upstream.axis_moving(1));
    lose_axis_1 = false;
    refuse_stops = true;
    rig.connect();
    refuse_stops = false;
    const std::size_t from = rig.upstream.puts().size();
    rig.driver.reset();
    CHECK(rig.puts_from(from) == std::vector<std::string>{"moveaxis 1 0"});
}

// #4022: a relink stop the upstream took ends the jog for good. A later Connect whose stops are all refused must not
// take that axis for a jog that still runs.
TEST_CASE("Remote Alpaca Telescope link loss - an axis a relink stop ended is no jog after the next refused stops",
          "[remotealpaca][telescope][goto-safety]") {
    StopFaults stops;
    Rig rig;
    stops.install(rig);
    rig.upstream.hold_motion(true);
    rig.connect();
    auto& t = *rig.driver;
    t.move_axis(0, 2.0);
    rig.lose();
    SECTION("the Connect that sent it succeeded, and a GoTo was lost later") {
        rig.connect();
        t.slew_to_coordinates_async(10.0, 10.0);
        rig.lose();
    }
    SECTION("AbortSlew taken, then a stop with no reply failed that Connect") {
        stops.mode = StopFaults::Mode::NoReply;
        require_alpaca_error([&] { t.set_connected(true); }, AlpacaError::DriverException);
    }
    REQUIRE_FALSE(rig.upstream.axis_moving(0));
    stops.mode = StopFaults::Mode::Refused;
    stops.aborts = true;
    rig.connect();
    stops.mode = StopFaults::Mode::Taken;
    const std::size_t from = rig.upstream.puts().size();
    rig.driver.reset();
    CHECK(rig.puts_from(from).empty());
}

// A stop refused at a Disconnect owes no relink stop, so that jog is over with its session. A GoTo lost in the next
// session owes its own stop, and must not bring the old axis back when that stop is refused.
TEST_CASE("Remote Alpaca Telescope link loss - a jog of an earlier session is no jog after the next refused stops",
          "[remotealpaca][telescope][goto-safety]") {
    StopFaults stops;
    Rig rig;
    stops.install(rig);
    rig.upstream.hold_motion(true);
    rig.connect();
    rig.driver->move_axis(1, 2.0);
    stops.mode = StopFaults::Mode::Refused;
    stops.aborts = true;
    rig.driver->set_connected(false);
    rig.connect();
    rig.driver->slew_to_coordinates_async(10.0, 10.0);
    rig.lose();
    rig.connect();
    stops.mode = StopFaults::Mode::Taken;
    const std::size_t from = rig.upstream.puts().size();
    rig.driver.reset();
    CHECK(rig.puts_from(from).empty());
}

// #4073: the same with AbortSlew refused, so only the axis's own MoveAxis(axis, 0) ends its jog, in a Connect that the
// next axis's stop then fails.
TEST_CASE("Remote Alpaca Telescope link loss - an axis its own relink stop ended is no jog after that Connect failed",
          "[remotealpaca][telescope][goto-safety]") {
    enum class Step : std::uint8_t { Script, SecondAxisFails, AllRefused };
    std::atomic<Step> step{Step::Script};
    Rig rig;
    rig.http.set_responder([&step, &rig](const alpacacore::test::FakeHttpClient::Request& request) {
        const bool put = request.method == "PUT";
        const bool abort = put && request.url.find("/abortslew") != std::string::npos;
        const bool stop = put && request.url.find("/moveaxis") != std::string::npos &&
                          request.form_body.find("Rate=0&") != std::string::npos;
        const Step now = step.load();
        if ((abort && now != Step::Script) || (stop && now == Step::AllRefused)) {
            return alpacacore::util::HttpResponse{200, R"({"ErrorNumber":1035,"ErrorMessage":"stop refused"})", {}};
        }
        if (stop && now == Step::SecondAxisFails && request.form_body.find("Axis=1") != std::string::npos) {
            return alpacacore::util::HttpResponse{500, "", {}};
        }
        return rig.upstream.answer(request);
    });
    rig.upstream.hold_motion(true);
    rig.connect();
    rig.driver->move_axis(0, 2.0);
    rig.lose();
    REQUIRE(rig.upstream.axis_moving(0));
    step = Step::SecondAxisFails;
    require_alpaca_error([&] { rig.driver->set_connected(true); }, AlpacaError::DriverException);
    REQUIRE_FALSE(rig.upstream.axis_moving(0));  // its own stop was taken before the next one failed
    step = Step::AllRefused;
    rig.connect();
    step = Step::Script;
    const std::size_t from = rig.upstream.puts().size();
    rig.driver.reset();
    CHECK(rig.puts_from(from).empty());
}

// Falsified by: remotealpaca_telescope_driver.cpp:1177 stop_move_axis_caps' `cap->cancel_all_and_join()` removed (the
// cap of a move still running stays parked on the clock after the Disconnect).
TEST_CASE("Remote Alpaca Telescope Disconnect - the cap of a move still running is joined",
          "[remotealpaca][telescope][goto-safety]") {
    Rig rig;
    rig.connect();
    rig.driver->move_axis(0, 1.0);
    REQUIRE(rig.clock.wait_for_waiters(2, kRendezvous));  // the poll and the cap
    rig.driver->set_connected(false);
    CHECK(rig.clock.waiter_count() == 0);
}

// Falsified by: remotealpaca_telescope_driver.cpp:1233 `other != axis &&` dropped (the axis's own flag reads as another
// axis that moves, so a cap verifying while a Disconnect waits reads the mount as stopped without asking, and keeps
// "the axis was stopped" for a stop the mount ignored).
TEST_CASE(
    "Remote Alpaca Telescope Disconnect - a cap verifying while a Disconnect waits still reads the mount's Slewing",
    "[remotealpaca][telescope][goto-safety]") {
    Rig rig;
    rig.connect();
    auto& t = *rig.driver;
    t.move_axis(0, 1.0);
    rig.upstream.set_put_error("moveaxis", 0, "");  // the stops are answered and ignored: the mount keeps slewing
    run_to_cap(rig);                                // the cap sent its first stop and verifies
    rig.clock.set_track_task_starts(false);         // the held body below never reaches the clock
    // A write held in its command body keeps the Disconnect waiting for the command slot with no upstream call open.
    std::mutex gate_mutex;
    std::condition_variable gate_cv;
    bool open = false;
    std::atomic<bool> held{false};
    std::atomic<bool> disconnect_waits{false};
    remote::seams_for_testing(t).command.set([&] {
        if (held.exchange(true)) return;
        std::unique_lock<std::mutex> lock(gate_mutex);
        gate_cv.wait(lock, [&] { return open; });
    });
    remote::seams_for_testing(t).command_waiting.set([&] { disconnect_waits = true; });
    std::atomic<int> write_code{0};
    std::thread writer;
    std::thread disconnector;
    struct Release {
        std::function<void()> fn;
        ~Release() { fn(); }
    } release{[&] {
        {
            std::lock_guard<std::mutex> lock(gate_mutex);
            open = true;
        }
        gate_cv.notify_all();
        if (writer.joinable()) writer.join();
        if (disconnector.joinable()) disconnector.join();
    }};
    writer = std::thread([&] { write_code = alpacacore::test::worker_code_of([&] { t.set_site_elevation(100.0); }); });
    REQUIRE(alpacacore::test::wait_until([&] { return held.load(); }, kRendezvous));
    disconnector = std::thread([&] { t.set_connected(false); });
    REQUIRE(alpacacore::test::wait_until([&] { return disconnect_waits.load(); }, kRendezvous));
    for (int i = 0; i < 3; ++i) rig.poll(alpacacore::util::kStopVerifyPollInterval);  // inside the first round
    CHECK(error_code_of([&] { (void)t.get_slewing(); }) == 0);
    release.fn();
    CHECK(write_code.load() == AlpacaError::NotConnected);  // it ran after the Disconnect began
}

// A motion PUT whose reply is lost may have started the mount: the MoveAxis sends its stop at once, and both it and a
// slew stay this server's motion, so a link lost next owes the relink stop.
TEST_CASE("Remote Alpaca Telescope motion - a motion PUT with no reply is stopped or owed, never orphaned",
          "[remotealpaca][telescope][goto-safety]") {
    for (const char* member : {"moveaxis", "slewtocoordinatesasync"}) {
        INFO(member);
        Rig rig;
        rig.upstream.hold_motion(true);
        std::atomic<bool> lose_reply{false};
        rig.http.set_responder([&](const alpacacore::test::FakeHttpClient::Request& request) {
            const bool target = request.method == "PUT" &&
                                request.url.find(std::string("/") + member) != std::string::npos &&
                                request.form_body.find("Rate=0&") == std::string::npos;
            auto reply = rig.upstream.answer(request);  // the upstream acts on it
            if (lose_reply.load() && target) return alpacacore::util::HttpResponse{500, "", {}};
            return reply;
        });
        rig.connect();
        auto& t = *rig.driver;
        lose_reply.store(true);
        if (std::string(member) == "moveaxis") {
            require_alpaca_error([&] { t.move_axis(0, 1.5); }, AlpacaError::DriverException);
            const auto puts = rig.upstream.puts();
            REQUIRE(puts.size() >= 2);
            CHECK(puts[puts.size() - 2] == "moveaxis 0 1.5");
            CHECK(puts.back() == "moveaxis 0 0");  // the best-effort stop
            CHECK_FALSE(rig.upstream.axis_moving(0));
            lose_reply.store(false);
        } else {
            require_alpaca_error([&] { t.slew_to_coordinates_async(3.0, 4.0); }, AlpacaError::DriverException);
            lose_reply.store(false);
        }
        rig.lose();
        rig.connect();
        CHECK(rig.upstream.calls("abortslew") == 1);
    }
}

// A MoveAxis whose PUT and best-effort stop both get no reply leaves an axis that may run: it is still capped, so the
// cap stops it at its deadline.
TEST_CASE("Remote Alpaca Telescope motion - a MoveAxis whose PUT and stop get no reply is still capped",
          "[remotealpaca][telescope][goto-safety]") {
    Rig rig;
    std::atomic<bool> lose_replies{false};
    rig.http.set_responder([&](const alpacacore::test::FakeHttpClient::Request& request) {
        const bool move = request.method == "PUT" && request.url.find("/moveaxis") != std::string::npos;
        if (lose_replies.load() && move) {
            // The move reaches the upstream and its reply is lost; the stop is lost before it arrives.
            if (request.form_body.find("Rate=0&") == std::string::npos) (void)rig.upstream.answer(request);
            return alpacacore::util::HttpResponse{500, "", {}};
        }
        return rig.upstream.answer(request);
    });
    rig.connect();
    lose_replies.store(true);
    require_alpaca_error([&] { rig.driver->move_axis(0, 1.5); }, AlpacaError::DriverException);
    lose_replies.store(false);
    REQUIRE(rig.upstream.axis_moving(0));
    run_to_cap(rig);
    CHECK(stop_steps_until_raised(rig, 40) >= 0);
    CHECK_FALSE(rig.upstream.axis_moving(0));
}

// A MoveAxis racing a Disconnect: the Disconnect's jog stops queue behind the move already sent (caller order), so an
// axis that move started is stopped; a move sent while the Disconnect runs is refused before its PUT.
TEST_CASE("Remote Alpaca Telescope Disconnect - a MoveAxis that races it is stopped or refused",
          "[remotealpaca][telescope][goto-safety]") {
    SECTION("a move whose PUT went out before the Disconnect is stopped by it") {
        Rig rig;
        alpacacore::test::Latch put_sent;
        std::atomic<bool> hold{false};
        rig.http.set_responder([&](const alpacacore::test::FakeHttpClient::Request& request) {
            auto reply = rig.upstream.answer(request);
            if (hold.load() && request.method == "PUT" && request.url.find("/moveaxis") != std::string::npos &&
                request.form_body.find("Rate=0&") == std::string::npos) {
                hold.store(false);
                put_sent.block();  // the move's body sits between its PUT and taking the axis as this server's
            }
            return reply;
        });
        rig.connect();
        hold.store(true);
        std::thread mover([&] { (void)error_code_of([&] { rig.driver->move_axis(0, 1.0); }); });
        CHECK(put_sent.wait_entered());
        alpacacore::test::Latch disconnect_waits;
        remote::seams_for_testing(*rig.driver).command_waiting.set([&] { disconnect_waits.block(); });
        std::thread disconnecter([&] { rig.driver->set_connected(false); });
        CHECK(disconnect_waits.wait_entered());  // the Disconnect's stops wait for the move: CHECK, the threads join
        disconnect_waits.release();
        put_sent.release();
        mover.join();
        disconnecter.join();
        CHECK_FALSE(rig.driver->get_connected());
        CHECK_FALSE(rig.upstream.axis_moving(0));
    }
    SECTION("a move sent while the Disconnect's stops run is refused") {
        std::atomic<bool> queued{false};
        Rig rig;
        alpacacore::test::Latch stop_sent;
        std::atomic<bool> hold{false};
        rig.http.set_responder([&](const alpacacore::test::FakeHttpClient::Request& request) {
            auto reply = rig.upstream.answer(request);
            if (hold.load() && request.method == "PUT" && request.url.find("/moveaxis") != std::string::npos &&
                request.form_body.find("Rate=0&") != std::string::npos) {
                hold.store(false);
                stop_sent.block();  // the Disconnect's stop of axis 0 is on the wire
            }
            return reply;
        });
        rig.connect();
        rig.driver->move_axis(0, 1.0);
        hold.store(true);
        std::thread disconnecter([&] { rig.driver->set_connected(false); });
        CHECK(stop_sent.wait_entered());
        // Refused in its caller, before it queues behind the Disconnect's stops (Falsified by: :990 run()'s
        // `proxy_.disconnecting()` replaced with false: the move waits for the order lock).
        remote::seams_for_testing(*rig.driver).command_waiting.set([&] { queued = true; });
        const int code = error_code_of([&] { rig.driver->move_axis(1, 1.0); });
        stop_sent.release();
        disconnecter.join();
        CHECK(code == AlpacaError::NotConnected);
        CHECK_FALSE(queued.load());
        CHECK_FALSE(rig.upstream.axis_moving(0));
        CHECK_FALSE(rig.upstream.axis_moving(1));
    }
}

// Falsified by: upstream_proxy.h:387 `disconnecting()` replaced with false (a slew body queued
// before a Disconnect sends its PUT while the Disconnect waits to stop the jogs), or `get_connected()` replaced with
// true (a slew body that starts after the poll lost the link sends its PUT and returns success).
TEST_CASE("Remote Alpaca Telescope motion - a slew body that starts after a Disconnect began or a loss sends nothing",
          "[remotealpaca][telescope][goto-safety]") {
    alpacacore::test::Latch body;
    alpacacore::test::Latch disconnect_waits;
    std::atomic<bool> held{false};
    Rig rig;
    rig.connect();
    rig.clock.set_track_task_starts(false);  // the held body below never reaches the clock
    remote::seams_for_testing(*rig.driver).command.set([&] {
        if (!held.exchange(true)) body.block();
    });
    int code = 0;
    std::thread slewer([&] { code = error_code_of([&] { rig.driver->slew_to_coordinates_async(1.0, 2.0); }); });
    CHECK(body.wait_entered());
    SECTION("a Disconnect began") {
        remote::seams_for_testing(*rig.driver).command_waiting.set([&] { disconnect_waits.block(); });
        std::thread disconnecter([&] { rig.driver->set_connected(false); });
        CHECK(disconnect_waits.wait_entered());  // the Disconnect has begun; the stops wait for the slew
        disconnect_waits.release();
        body.release();
        slewer.join();
        disconnecter.join();
    }
    SECTION("the poll lost the link") {
        rig.http.refuse_next(1);
        rig.clock.advance(std::chrono::seconds(1));
        CHECK(rig.clock.wait_for_woken_settled(kRendezvous));
        CHECK_FALSE(rig.driver->get_connected());
        body.release();
        slewer.join();
    }
    CHECK(code == AlpacaError::NotConnected);
    CHECK(rig.upstream.calls("slewtocoordinatesasync") == 0);
}

// A SiteLatitude write whose caller passed its checks before a Disconnect, released after the next Connect.
TEST_CASE("Remote Alpaca Telescope Disconnect - a write checked before it writes nothing over the next Connect's reads",
          "[remotealpaca][telescope][unit]") {
    alpacacore::test::Latch first_held;
    alpacacore::test::Latch waiting;
    std::atomic<bool> a_held{false};
    std::atomic<int> code{0};
    Rig rig;
    rig.connect();
    auto& t = *rig.driver;
    remote::seams_for_testing(t).command.set([&] {
        if (!a_held.exchange(true)) first_held.block();
    });
    remote::seams_for_testing(t).command_waiting.set([&] { waiting.block(); });
    std::thread a([&] { t.set_tracking(true); });  // holds the command order
    CHECK(first_held.wait_entered());
    std::thread b([&] { code = alpacacore::test::worker_code_of([&] { t.set_site_latitude(10.0); }); });
    CHECK(waiting.wait_entered());  // checked while connected, waits for the order
    first_held.release();
    a.join();
    t.set_connected(false);
    rig.connect();
    waiting.release();
    b.join();
    CHECK(code.load() == AlpacaError::NotConnected);
    CHECK(t.get_site_latitude() == 51.5);  // what the Connect read
}

// A rate write that waited behind another command while the link was lost, and runs while the next Connect has no frame
// yet: the re-anchor finds no frame, and the write is refused.
// Falsified by: remotealpaca_telescope_driver.cpp reanchor_offset_model() reading the frame with `state.read().value()`
// instead of checking it (the caller gets a bad optional access, not NotConnected).
TEST_CASE("Remote Alpaca Telescope Connect - a rate write from before it finds no frame and is refused",
          "[remotealpaca][telescope][unit][issue3371]") {
    alpacacore::test::Latch first_held;
    alpacacore::test::Latch waiting;
    std::atomic<bool> a_held{false};
    std::atomic<int> code{0};
    Rig rig;
    rig.connect();
    auto& t = *rig.driver;
    remote::seams_for_testing(t).command.set([&] {
        if (!a_held.exchange(true)) first_held.block();
    });
    remote::seams_for_testing(t).command_waiting.set([&] { waiting.block(); });
    std::thread a([&] { t.set_tracking(true); });  // holds the command order
    CHECK(first_held.wait_entered());
    std::thread b([&] { code = alpacacore::test::worker_code_of([&] { t.set_right_ascension_rate(0.6); }); });
    CHECK(waiting.wait_entered());  // checked while connected, waits for the order
    first_held.release();
    a.join();
    rig.http.refuse_next(1);
    rig.clock.advance(std::chrono::seconds(1));
    CHECK(alpacacore::test::wait_until([&] { return !t.get_connected(); }, kRendezvous));

    rig.http.stall("/interfaceversion");  // the Connect's first call, after it dropped the old frame
    std::thread connector([&] { (void)alpacacore::test::worker_code_of([&] { t.set_connected(true); }); });
    CHECK(alpacacore::test::wait_until([&] { return rig.http.stalled() == 1; }, kRendezvous));
    waiting.release();
    b.join();
    rig.http.release_stall();
    connector.join();
    CHECK(code.load() == AlpacaError::NotConnected);
    const auto puts = rig.puts_from(0);
    CHECK(std::count(puts.begin(), puts.end(), "rightascensionrate") == 0);
    CHECK(t.get_connected());
}

// The other axis's move is this server's too: the whole mount's Slewing reads as stopped for the axis being verified.
TEST_CASE("Remote Alpaca Telescope MoveAxis - one axis's cap stops that axis only and verifies while the other moves",
          "[remotealpaca][telescope][goto-safety]") {
    Rig rig;
    rig.connect();
    auto& t = *rig.driver;
    t.move_axis(0, 1.0);
    for (int s = 0; s < 30; ++s) rig.poll();
    t.move_axis(1, 1.0);
    for (int s = 0; s < 30; ++s) rig.poll();
    CHECK(stop_steps_until_raised(rig, 40) >= 0);
    CHECK_FALSE(rig.upstream.axis_moving(0));
    CHECK(rig.upstream.axis_moving(1));
    CHECK(alpaca_error_message([&] { (void)t.get_slewing(); }, AlpacaError::DriverException).find("axis was stopped") !=
          std::string::npos);
}

// The same with a third movable axis: this server's MoveAxis on axis 2 is another axis too, so the axis-0 cap reads
// the mount's Slewing as stopped for its own axis and verifies, rather than resending and raising kStopNotVerifiedText.
TEST_CASE("Remote Alpaca Telescope MoveAxis - an axis-0 cap verifies while this server's axis-2 MoveAxis runs",
          "[remotealpaca][telescope][goto-safety]") {
    Rig rig;
    rig.upstream.set_for("canmoveaxis", "2", "true");
    rig.upstream.set_for("axisrates", "2", "[{\"Maximum\":4.0,\"Minimum\":0.0}]");
    rig.connect();
    auto& t = *rig.driver;
    REQUIRE(t.get_can_move_axis(2));
    t.move_axis(0, 1.0);
    for (int s = 0; s < 30; ++s) rig.poll();
    t.move_axis(2, 1.0);
    for (int s = 0; s < 30; ++s) rig.poll();
    CHECK(stop_steps_until_raised(rig, 40) >= 0);
    CHECK_FALSE(rig.upstream.axis_moving(0));
    CHECK(rig.upstream.axis_moving(2));
    const auto puts = rig.upstream.puts();
    CHECK(std::count(puts.begin(), puts.end(), "moveaxis 0 0") == 1);  // verified on the first stop, never resent
    CHECK(alpaca_error_message([&] { (void)t.get_slewing(); }, AlpacaError::DriverException).find("axis was stopped") !=
          std::string::npos);
}

// An axis-2 cap while this server's MoveAxis runs on axis 0 or 1: the mount's Slewing stays true and that axis's
// coordinate keeps moving, so the cap verifies only when it reads Slewing as stopped and pins that coordinate (axis 0
// RA, axis 1 Dec). It then verifies on its one stop.
TEST_CASE(
    "Remote Alpaca Telescope MoveAxis - an axis-2 cap verifies while this server's axis-0 or axis-1 MoveAxis runs",
    "[remotealpaca][telescope][goto-safety]") {
    for (const int other : {0, 1}) {
        INFO("axis " << other << " runs");
        Rig rig;
        rig.upstream.set_for("canmoveaxis", "2", "true");
        rig.upstream.set_for("axisrates", "2", "[{\"Maximum\":4.0,\"Minimum\":0.0}]");
        rig.upstream.move_positions(true);
        rig.connect();
        auto& t = *rig.driver;
        REQUIRE(t.get_can_move_axis(2));
        t.move_axis(2, 1.0);
        for (int s = 0; s < 30; ++s) rig.poll();
        t.move_axis(other, 1.0);
        for (int s = 0; s < 30; ++s) rig.poll();
        CHECK(stop_steps_until_raised(rig, 40) >= 0);
        CHECK_FALSE(rig.upstream.axis_moving(2));
        CHECK(rig.upstream.axis_moving(other));
        const auto puts = rig.upstream.puts();
        CHECK(std::count(puts.begin(), puts.end(), "moveaxis 2 0") == 1);  // verified on the first stop
        CHECK(alpaca_error_message([&] { (void)t.get_slewing(); }, AlpacaError::DriverException)
                  .find("axis was stopped") != std::string::npos);
    }
}

TEST_CASE(
    "Remote Alpaca Telescope MoveAxis - a cap stop the upstream ignores is sent three times and Slewing raises it",
    "[remotealpaca][telescope][goto-safety]") {
    Rig rig;
    rig.connect();
    auto& t = *rig.driver;
    t.move_axis(0, 1.0);
    // The upstream answers the stop but its mount keeps slewing.
    rig.upstream.set_put_error("moveaxis", 0, "");
    run_to_cap(rig);
    CHECK(stop_steps_until_raised(rig, 40) >= 0);
    const auto puts = rig.upstream.puts();
    CHECK(std::count(puts.begin(), puts.end(), "moveaxis 0 0") == alpacacore::util::kStopResendRounds);
    CHECK(alpaca_error_message([&] { (void)t.get_slewing(); }, AlpacaError::DriverException) ==
          alpacacore::util::kStopNotVerifiedText);
    // A reconnect ends the kept outcome.
    t.set_connected(false);
    rig.connect();
    CHECK(error_code_of([&] { (void)t.get_slewing(); }) == 0);
}

// Falsified by: remotealpaca_telescope_driver.cpp:1258 the cap stop's `axis_moving(axis)` replaced with true (a cap
// still verifying resends its stop for an axis a MoveAxis with no reply already stopped).
TEST_CASE(
    "Remote Alpaca Telescope MoveAxis - a cap verifying when a MoveAxis with no reply was stopped sends no more stops",
    "[remotealpaca][telescope][goto-safety]") {
    Rig rig;
    std::atomic<bool> lose_moves{false};
    rig.http.set_responder([&](const alpacacore::test::FakeHttpClient::Request& request) {
        const bool move = request.method == "PUT" && request.url.find("/moveaxis") != std::string::npos &&
                          request.form_body.find("Rate=0&") == std::string::npos;
        if (lose_moves.load() && move) return alpacacore::util::HttpResponse{500, "", {}};
        return rig.upstream.answer(request);
    });
    rig.connect();
    auto& t = *rig.driver;
    t.move_axis(0, 1.0);
    rig.upstream.set_put_error("moveaxis", 0, "");  // the stops are answered and ignored: the mount keeps slewing
    run_to_cap(rig);                                // the cap sent its first stop and verifies
    lose_moves.store(true);
    require_alpaca_error([&] { t.move_axis(0, 1.5); }, AlpacaError::DriverException);
    REQUIRE(rig.upstream.puts().back() == "moveaxis 0 0");  // answered: the axis is no longer this server's
    const std::size_t from = rig.upstream.puts().size();
    for (int i = 0; i < 16; ++i) rig.poll(alpacacore::util::kStopVerifyPollInterval);
    CHECK(rig.puts_from(from).empty());
}

// Falsified by: remotealpaca_telescope_driver.cpp:1273 `axis_moving(0)` or :1274 `axis_moving(1)` replaced with true,
// or :1234 axis_moving() replaced with true (the cap pins the coordinate another client's MoveAxis drives and verifies
// its stop on the first one).
TEST_CASE("Remote Alpaca Telescope MoveAxis - a cap does not pin a coordinate another client's MoveAxis drives",
          "[remotealpaca][telescope][goto-safety]") {
    for (const int own : {1, 0}) {
        const int foreign = 1 - own;
        INFO("this server's axis " << own << ", another client's axis " << foreign);
        Rig rig;
        rig.upstream.set_for("canmoveaxis", "2", "true");
        rig.upstream.set_for("axisrates", "2", "[{\"Maximum\":4.0,\"Minimum\":0.0}]");
        rig.upstream.move_positions(true);
        rig.connect();
        auto& t = *rig.driver;
        t.move_axis(own, 1.0);
        for (int s = 0; s < 30; ++s) rig.poll();
        t.move_axis(2, 1.0);  // so the own axis's cap reads the mount's Slewing as stopped
        {
            alpacacore::test::FakeHttpClient::Request other;
            other.method = "PUT";
            other.url = "http://127.0.0.1:11111/api/v1/telescope/0/moveaxis";
            other.form_body = "Axis=" + std::to_string(foreign) + "&Rate=1&ClientID=9&ClientTransactionID=1";
            (void)rig.upstream.answer(other);
        }
        for (int s = 0; s < 30; ++s) rig.poll();
        CHECK(stop_steps_until_raised(rig, 40) >= 0);
        const auto puts = rig.upstream.puts();
        CHECK(std::count(puts.begin(), puts.end(), "moveaxis " + std::to_string(own) + " 0") ==
              alpacacore::util::kStopResendRounds);
        CHECK(alpaca_error_message([&] { (void)t.get_slewing(); }, AlpacaError::DriverException) ==
              alpacacore::util::kStopNotVerifiedText);
    }
}

// Falsified by: remotealpaca_telescope_driver.cpp:1263 or :1269 `proxy_.connected()` replaced with true (the cap GETs
// slewing or rightascension on the lost link), or :1224 `get_connected()` replaced with true (the cap's outcome on the
// lost link ends the MoveAxis in the lease book).
TEST_CASE("Remote Alpaca Telescope link loss - a cap whose deadline passes on the lost link reads nothing",
          "[remotealpaca][telescope][goto-safety][move-axis-lease]") {
    Rig rig;
    rig.connect();
    auto& t = *rig.driver;
    auto& book = t.move_axis_leases();
    t.move_axis(0, 2.0);
    book.note_move_axis("client-1", 0, 2.0, std::chrono::steady_clock::now(), book.generation());
    // The poll and the cap: once the poll has ended, nothing below would wait for a cap that had not parked yet.
    REQUIRE(rig.clock.wait_for_waiters(2, kRendezvous));
    rig.lose();
    const auto slewing = rig.upstream.calls("slewing");
    const auto ra = rig.upstream.calls("rightascension");
    run_to_cap(rig);
    for (int i = 0; i < 16; ++i) rig.poll(alpacacore::util::kStopVerifyPollInterval);  // past the verify budget
    CHECK(rig.upstream.calls("slewing") == slewing);
    CHECK(rig.upstream.calls("rightascension") == ra);
    CHECK(book.move_axis_running());
}

// ── [goto-safety]: the relink stop ──────────────────────────────────────────────────────────────────────────────

TEST_CASE("Remote Alpaca Telescope link loss - a Connect after a loss during a GoTo stops the mount first",
          "[remotealpaca][telescope][goto-safety]") {
    Rig rig;
    rig.upstream.hold_motion(true);
    rig.connect();
    auto& t = *rig.driver;
    t.slew_to_coordinates_async(10.0, 10.0);
    rig.lose();
    // Lost mid-slew: Slewing is unknown (NotConnected), never false.
    require_alpaca_error([&] { (void)t.get_slewing(); }, AlpacaError::NotConnected);
    const std::size_t from = rig.upstream.puts().size();
    rig.connect();
    // The forwarded Connect, then the stops, before any client command; the first frame reads the mount still.
    CHECK(rig.puts_from(from) == std::vector<std::string>{"connect", "abortslew", "moveaxis 0 0", "moveaxis 1 0"});
    CHECK_FALSE(t.get_slewing());
    // Sent once: the next relink owes nothing.
    t.set_connected(false);
    rig.connect();
    CHECK(rig.upstream.calls("abortslew") == 1);
}

// Falsified by: remotealpaca_telescope_driver.cpp:1084 `driver_motion_ = before` assigned true (a slew the upstream
// refused stays this server's motion, and the Connect after a loss sends a relink AbortSlew).
TEST_CASE("Remote Alpaca Telescope link loss - a slew the upstream refused owes no relink stop",
          "[remotealpaca][telescope][goto-safety]") {
    Rig rig;
    rig.connect();
    auto& t = *rig.driver;
    t.park();
    rig.poll();
    REQUIRE(t.get_at_park());
    require_alpaca_error([&] { t.slew_to_coordinates_async(1.0, 1.0); }, AlpacaError::InvalidWhileParked);
    rig.lose();
    rig.connect();
    CHECK(rig.upstream.calls("abortslew") == 0);
}

TEST_CASE("Remote Alpaca Telescope link loss - a MoveAxis the lost link left running is stopped by the reconnect",
          "[remotealpaca][telescope][goto-safety]") {
    Rig rig;
    rig.connect();
    rig.driver->move_axis(1, 3.0);
    rig.lose();
    rig.connect();
    CHECK(rig.upstream.calls("abortslew") == 1);
    CHECK_FALSE(rig.upstream.axis_moving(1));
}

// Falsified by: remotealpaca_telescope_driver.cpp:1161 end_motion_session's `std::any_of(axis_moving_ ...)` replaced
// with false (a MoveAxis still this server's after a poll read Slewing false owes no relink stop).
TEST_CASE(
    "Remote Alpaca Telescope link loss - a MoveAxis running after a poll read Slewing false is stopped by the "
    "reconnect",
    "[remotealpaca][telescope][goto-safety]") {
    Rig rig;
    rig.connect();
    rig.driver->move_axis(1, 1.0);
    rig.upstream.set("slewing", "false");  // after the PUT, which writes Slewing true
    rig.poll();                            // ends this server's motion; axis 1 stays this server's MoveAxis
    rig.lose();
    rig.connect();
    CHECK(rig.upstream.calls("abortslew") == 1);
}

// Falsified by: remotealpaca_telescope_driver.cpp:1163 end_motion_session's `driver_motion_ = false` assigned true
// (another client's slew running at Connect keeps it set, and a loss then owes a relink stop).
TEST_CASE("Remote Alpaca Telescope link loss - another client's slew running at Connect owes no relink stop",
          "[remotealpaca][telescope][goto-safety]") {
    Rig rig;
    rig.connect();
    rig.upstream.hold_motion(true);
    {
        alpacacore::test::FakeHttpClient::Request other;
        other.method = "PUT";
        other.url = "http://127.0.0.1:11111/api/v1/telescope/0/slewtocoordinatesasync";
        other.form_body = "RightAscension=3&Declination=3&ClientID=9&ClientTransactionID=1";
        (void)rig.upstream.answer(other);
    }
    rig.driver->set_connected(false);
    rig.connect();  // the first frame reads Slewing true: another client's slew
    REQUIRE(rig.driver->get_slewing());
    rig.lose();
    rig.connect();
    CHECK(rig.upstream.calls("abortslew") == 0);
}

// Falsified by: remotealpaca_telescope_driver.cpp:1405 `frame.slewing.value` (has_value) replaced with true (a Slewing
// read that answers an error ends this server's GoTo, so a loss owes no relink stop; it reads the empty optional).
TEST_CASE("Remote Alpaca Telescope link loss - a GoTo whose Slewing read answers an error still owes the relink stop",
          "[remotealpaca][telescope][goto-safety]") {
    Rig rig;
    rig.upstream.hold_motion(true);
    rig.connect();
    rig.driver->slew_to_coordinates_async(10.0, 10.0);
    rig.upstream.set_error("slewing", 0x500, "Slewing unavailable");
    rig.poll();
    rig.lose();
    rig.connect();
    CHECK(rig.upstream.calls("abortslew") == 1);
}

TEST_CASE("Remote Alpaca Telescope link loss - the stop is kept across the client's disconnect of the lost link",
          "[remotealpaca][telescope][goto-safety]") {
    Rig rig;
    rig.upstream.hold_motion(true);
    rig.connect();
    rig.driver->park();
    rig.lose();
    rig.driver->set_connected(false);  // the lost link is not told (nothing to tell), and the stop stays owed
    rig.connect();
    CHECK(rig.upstream.calls("abortslew") == 1);
}

TEST_CASE("Remote Alpaca Telescope link loss - a connect whose stop gets no reply fails, and the next one sends it",
          "[remotealpaca][telescope][goto-safety]") {
    Rig rig;
    rig.upstream.hold_motion(true);
    rig.connect();
    rig.driver->slew_to_coordinates_async(10.0, 10.0);
    rig.lose();
    // The abortslew PUT gets HTTP 500: no usable reply.
    std::atomic<bool> abort_silent{true};
    rig.http.set_responder([&](const alpacacore::test::FakeHttpClient::Request& request) {
        if (abort_silent.load() && request.method == "PUT" && request.url.find("/abortslew") != std::string::npos) {
            return alpacacore::util::HttpResponse{500, "", {}};
        }
        return rig.upstream.answer(request);
    });
    require_alpaca_error([&] { rig.driver->set_connected(true); }, AlpacaError::DriverException);
    CHECK_FALSE(rig.driver->get_connected());
    CHECK(rig.upstream.calls("abortslew") == 0);  // the HTTP 500 never reached the script
    abort_silent.store(false);
    rig.connect();
    CHECK(rig.upstream.calls("abortslew") == 1);
    CHECK_FALSE(rig.driver->get_slewing());
}

TEST_CASE(
    "Remote Alpaca Telescope link loss - the relink stop goes out whatever Slewing reads, only for this server's "
    "motion",
    "[remotealpaca][telescope][goto-safety]") {
    SECTION("this server's slew ended upstream before the relink: the stop still goes out") {
        Rig rig;
        rig.upstream.hold_motion(true);
        rig.connect();
        rig.driver->slew_to_coordinates_async(10.0, 10.0);
        rig.lose();
        rig.upstream.finish_motion();
        rig.connect();
        CHECK(rig.upstream.calls("abortslew") == 1);
    }
    SECTION("another client's slew: a poll saw this server's own end first") {
        Rig rig;
        rig.connect();
        rig.driver->slew_to_coordinates_async(10.0, 10.0);  // lands at once upstream
        rig.poll();                                         // measured after it: this server's motion ended
        rig.upstream.hold_motion(true);
        {
            // Another client starts a slew upstream.
            alpacacore::test::FakeHttpClient::Request other;
            other.method = "PUT";
            other.url = "http://127.0.0.1:11111/api/v1/telescope/0/slewtocoordinatesasync";
            other.form_body = "RightAscension=3&Declination=3&ClientID=9&ClientTransactionID=1";
            (void)rig.upstream.answer(other);
        }
        rig.lose();
        rig.connect();
        CHECK(rig.upstream.calls("abortslew") == 0);
    }
}

// ── [goto-safety]: a time limit's stop that the upstream only answered (#4421) ──────────────────────────────────

using Puts = std::vector<std::string>;

// A connected driver whose MoveAxis can run into its 60 s limit. In StopFaults::Mode::Ignored the upstream answers each
// stop and turns on, and the position it reports moves.
struct IgnoredLimitRig {
    StopFaults stops;
    Rig rig;

    IgnoredLimitRig() {
        stops.install(rig);
        stops.aborts = true;
        rig.upstream.set_for("canmoveaxis", "2", "true");
        rig.upstream.set_for("axisrates", "2", "[{\"Maximum\":4.0,\"Minimum\":0.0}]");
        rig.upstream.move_positions(true);
        rig.upstream.hold_motion(true);
        rig.connect();
    }

    TelescopeDriver& driver() { return *rig.driver; }

    // A MoveAxis that runs to its limit, whose first stop has then gone out.
    void run_to_limit(int axis = 0) {
        const auto parked = rig.clock.waiter_threads();
        driver().move_axis(axis, 2.0);
        REQUIRE(rig.clock.wait_for_waiter_other_than(parked, kRendezvous));
        run_to_cap(rig);
    }

    // The limit's stops are ignored, and its check has given up.
    void ignore_limit(int axis = 0) {
        stops.mode = StopFaults::Mode::Ignored;
        run_to_limit(axis);
        REQUIRE(stop_steps_until_raised(rig, 40) >= 0);
        REQUIRE(alpaca_error_message([&] { (void)driver().get_slewing(); }, AlpacaError::DriverException) ==
                alpacacore::util::kStopNotVerifiedText);
        REQUIRE(stops.ignored == alpacacore::util::kStopResendRounds);
        REQUIRE(rig.upstream.axis_moving(axis));
    }

    void polls(int count) {
        for (int i = 0; i < count; ++i) rig.poll();
    }

    // What the next Connect sends to an upstream that obeys.
    Puts next_connect() {
        stops.mode = StopFaults::Mode::Taken;
        const std::size_t from = rig.upstream.puts().size();
        rig.connect();
        return rig.puts_from(from);
    }
};

const Puts kNoStop{"connect"};
const Puts kOwedStop{"connect", "abortslew", "moveaxis 0 0", "moveaxis 1 0", "moveaxis 2 0"};

// The upstream answers the limit's stop and the stop that ends the MoveAxis after it, and the axis turns on. Only the
// next Connect can stop it then.
TEST_CASE("Remote Alpaca Telescope MoveAxis - the next Connect stops an axis that ignored its time limit (#4421)",
          "[remotealpaca][telescope][goto-safety]") {
    enum class Then : std::uint8_t {
        DuringCheck,
        Disconnect,
        Stop,
        Abort,
        RefusedGoto,
        SamePierSide,
        RefusedCap,
        LostMove,
        OtherAxisMoved,
        LostLink
    };
    const auto then =
        GENERATE(Then::DuringCheck, Then::Disconnect, Then::Stop, Then::Abort, Then::RefusedGoto, Then::SamePierSide,
                 Then::RefusedCap, Then::LostMove, Then::OtherAxisMoved, Then::LostLink);
    CAPTURE(then);
    IgnoredLimitRig limit;
    Rig& rig = limit.rig;
    auto& t = limit.driver();
    if (then == Then::DuringCheck) {
        limit.stops.mode = StopFaults::Mode::Ignored;
        limit.run_to_limit();
        REQUIRE(limit.stops.ignored == 1);
        CHECK(error_code_of([&] { (void)t.get_slewing(); }) == 0);  // no verdict yet
    } else {
        limit.ignore_limit();
    }
    int ignored = limit.stops.ignored + 1;  // one stop ends the MoveAxis
    switch (then) {
        case Then::DuringCheck:
        case Then::Disconnect:
            break;  // the Disconnect's stop is the one that follows
        case Then::Stop:
            t.move_axis(0, 0.0);
            break;
        case Then::Abort:
            t.abort_slew();
            break;
        case Then::RefusedGoto:  // the stop in front of it is answered
            rig.upstream.set_put_error("slewtocoordinatesasync", 0x40B, "slew refused");
            require_alpaca_error([&] { t.slew_to_coordinates_async(10.0, 10.0); }, AlpacaError::InvalidOperation);
            break;
        case Then::SamePierSide:  // the upstream takes the write and has nothing to flip
            t.set_side_of_pier(t.get_side_of_pier());
            break;
        case Then::RefusedCap:  // the upstream takes the new MoveAxis, and then the stop of its missing cap
            remote::seams_for_testing(t).move_axis_cap_spawn.set([](const std::function<void()>&) -> std::thread {
                throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
            });
            require_alpaca_error([&] { t.move_axis(0, 1.0); }, AlpacaError::DriverException);
            break;
        case Then::LostMove:  // a MoveAxis with no reply, and the stop after it
            rig.http.fail_next(1);
            require_alpaca_error([&] { t.move_axis(0, 1.0); }, AlpacaError::DriverException);
            break;
        case Then::OtherAxisMoved:  // a new MoveAxis ends the record of its own axis only
            t.move_axis(0, 0.0);
            t.move_axis(1, 1.0);
            ++ignored;  // the Disconnect stops axis 1
            break;
        case Then::LostLink:  // the upstream does not count the MoveAxis as a slew
            rig.upstream.set("slewing", "false");
            t.move_axis(0, 0.0);
            limit.polls(3);
            CHECK_FALSE(t.get_slewing());
            rig.lose();
            break;
    }
    t.set_connected(false);
    CHECK(limit.stops.ignored == ignored);
    REQUIRE(rig.upstream.axis_moving(0));
    CHECK(limit.next_connect() == kOwedStop);
    CHECK_FALSE(rig.upstream.axis_moving(0));
    t.set_connected(false);
    CHECK(limit.next_connect() == kNoStop);
}

// An extra stop could end a motion of another client, so a stop that is done with owes nothing. Each ending is
// followed by the Disconnect at once, with no poll that could have seen the mount at rest.
TEST_CASE("Remote Alpaca Telescope MoveAxis - the next Connect owes no stop once a time limit is done with (#4421)",
          "[remotealpaca][telescope][goto-safety]") {
    IgnoredLimitRig limit;
    Rig& rig = limit.rig;
    auto& t = limit.driver();
    SECTION("the check verified the limit's stop") {
        limit.run_to_limit();
        REQUIRE(stop_steps_until_raised(rig, 40) >= 0);
        REQUIRE_FALSE(rig.upstream.axis_moving(0));
    }
    SECTION("no limit sent a stop") {
        t.move_axis(0, 2.0);
        limit.stops.mode = StopFaults::Mode::Ignored;
        t.move_axis(0, 0.0);
    }
    SECTION("a new MoveAxis") {
        limit.ignore_limit();
        t.move_axis(0, 1.0);
    }
    SECTION("the next Connect finds the mount parked, and it refuses the owed stop (#4022)") {
        limit.ignore_limit();
        t.set_connected(false);
        rig.upstream.hold_motion(false);  // the Park lands at once
        park_by_another_client(rig);
        CHECK(limit.next_connect() == kOwedStop);
        CHECK(t.get_at_park());
    }
    SECTION("the mount is parked before the limit, and it refuses the limit's stop (#4022)") {
        t.move_axis(0, 2.0);
        rig.upstream.hold_motion(false);  // the Park lands at once
        park_by_another_client(rig);
        run_to_cap(rig);
        CHECK(rig.upstream.puts().back() == "moveaxis 0 0");
        CHECK(t.get_at_park());
    }
    SECTION("a new motion that the upstream took") {
        using Command = std::pair<const char*, std::function<void(TelescopeDriver&)>>;
        const auto& [member, send] = GENERATE(values<Command>(
            {{"slewtocoordinatesasync", [](TelescopeDriver& d) { d.slew_to_coordinates_async(10.0, 10.0); }},
             {"slewtotargetasync", [](TelescopeDriver& d) { d.slew_to_target_async(); }},
             {"slewtoaltazasync", [](TelescopeDriver& d) { d.slew_to_alt_az_async(50.0, 90.0); }},
             {"park", [](TelescopeDriver& d) { d.park(); }},
             {"findhome", [](TelescopeDriver& d) { d.find_home(); }}}));
        CAPTURE(member);
        t.set_target_right_ascension(10.0);
        t.set_target_declination(10.0);
        limit.ignore_limit();
        send(t);
        CHECK(rig.upstream.puts().back() == member);
    }
    t.set_connected(false);
    CHECK(limit.next_connect() == kNoStop);
}

// A poll ends the record only by the test of the stop check, and only once another stop ended the MoveAxis.
TEST_CASE("Remote Alpaca Telescope MoveAxis - only polls of a mount at rest end an ignored time limit (#4421)",
          "[remotealpaca][telescope][goto-safety]") {
    IgnoredLimitRig limit;
    Rig& rig = limit.rig;
    auto& t = limit.driver();
    const auto other_client_stops_axis_0 = [&] {
        alpacacore::test::FakeHttpClient::Request other;
        other.method = "PUT";
        other.url = "http://127.0.0.1:11111/api/v1/telescope/0/moveaxis";
        other.form_body = "Axis=0&Rate=0&ClientID=9&ClientTransactionID=1";
        (void)rig.upstream.answer(other);
    };
    bool owed = true;
    SECTION("at rest after the next stop") {
        const int axis = GENERATE(0, 1);
        CAPTURE(axis);
        limit.ignore_limit(axis);
        limit.stops.mode = StopFaults::Mode::Taken;
        t.move_axis(axis, 0.0);
        limit.polls(2);
        owed = false;
    }
    SECTION("the position turns on, and Slewing reads false") {
        limit.ignore_limit();
        t.move_axis(0, 0.0);
        rig.upstream.set("slewing", "false");
        limit.polls(3);
    }
    SECTION("one still position after the next stop, whatever the polls before it read") {
        limit.ignore_limit();
        other_client_stops_axis_0();
        limit.polls(3);
        t.move_axis(0, 0.0);
        limit.polls(1);
    }
    SECTION("still, and Slewing reads true") {
        limit.ignore_limit();
        limit.stops.mode = StopFaults::Mode::Taken;
        t.move_axis(0, 0.0);
        rig.upstream.set("slewing", "true");
        limit.polls(3);
    }
    SECTION("still, and Slewing answers an error") {
        limit.ignore_limit();
        limit.stops.mode = StopFaults::Mode::Taken;
        t.move_axis(0, 0.0);
        rig.upstream.set_error("slewing", 0x500, "Slewing unavailable");
        limit.polls(3);
    }
    SECTION("the position answers an error") {
        const char* member = GENERATE("rightascension", "declination");
        limit.ignore_limit();
        limit.stops.mode = StopFaults::Mode::Taken;
        t.move_axis(0, 0.0);
        rig.upstream.set_error(member, 0x500, "no position");
        limit.polls(3);
    }
    SECTION("axis 2, which RightAscension and Declination do not show") {
        limit.ignore_limit(2);
        t.move_axis(2, 0.0);
        rig.upstream.set("slewing", "false");
        limit.polls(3);
    }
    SECTION("at rest while the limit that was not verified stands") {
        limit.ignore_limit();
        other_client_stops_axis_0();
        limit.polls(3);
        require_alpaca_error([&] { (void)t.get_slewing(); }, AlpacaError::DriverException);
    }
    t.set_connected(false);
    CHECK(limit.next_connect() == (owed ? kOwedStop : kNoStop));
}

// The stop stays owed until the upstream takes it.
TEST_CASE("Remote Alpaca Telescope MoveAxis - a Connect whose stop is not taken keeps an ignored time limit (#4421)",
          "[remotealpaca][telescope][goto-safety]") {
    IgnoredLimitRig limit;
    Rig& rig = limit.rig;
    auto& t = limit.driver();
    limit.ignore_limit();
    t.move_axis(0, 0.0);
    t.set_connected(false);
    SECTION("no reply: the Connect fails") {
        limit.stops.mode = StopFaults::Mode::NoReply;
        require_alpaca_error([&] { t.set_connected(true); }, AlpacaError::DriverException);
    }
    SECTION("the Connect fails before its stops") {
        rig.http.fail_next(1);
        require_alpaca_error([&] { t.set_connected(true); }, AlpacaError::DriverException);
    }
    SECTION("AbortSlew refused: the axis's own stop is enough") {
        rig.upstream.set_put_error("abortslew", 0x40B, "AbortSlew refused");
    }
    SECTION("refused: the axis is this server's again, and the Disconnect's stop is ignored too") {
        limit.stops.mode = StopFaults::Mode::Refused;
        rig.connect();
        limit.polls(3);
        limit.stops.mode = StopFaults::Mode::Ignored;
        const int ignored = limit.stops.ignored;
        t.set_connected(false);
        CHECK(limit.stops.ignored == ignored + 1);
    }
    REQUIRE(rig.upstream.axis_moving(0));
    CHECK(limit.next_connect() == kOwedStop);
    CHECK_FALSE(rig.upstream.axis_moving(0));
    t.set_connected(false);
    CHECK(limit.next_connect() == kNoStop);
}

// #2819: the proxied telescope's pier side and limits are the upstream server's, not AlpacaBridge's, so it does not
// list motionsafety and Ara and the guider refuse automated polar alignment through it (fail closed).
TEST_CASE("Remote Alpaca Telescope Driver - motionsafety is not listed or answered",
          "[remotealpaca][telescope][unit][goto-safety]") {
    Rig rig;
    rig.connect();
    auto& t = *rig.driver;
    const auto actions = t.get_supported_actions();
    CHECK(std::find(actions.begin(), actions.end(), "motionsafety") == actions.end());
    CHECK_FALSE(t.can_action("motionsafety"));
    require_alpaca_error([&] { (void)t.action("motionsafety", ""); }, AlpacaError::ActionNotImplemented);
    CHECK(rig.upstream.calls("action") == 0);
}

TEST_CASE("Remote Alpaca Telescope Driver - AxisRate is the first range of AxisRates, or none",
          "[remotealpaca][telescope][unit]") {
    Rig rig;
    rig.connect();
    CHECK(rig.driver->get_axis_rate_range(0) == std::pair<double, double>{0.0, 4.0});
    CHECK(rig.driver->get_axis_rate_range(2) == std::pair<double, double>{0.0, 0.0});  // axis 2 has no rates
}

TEST_CASE(
    "Remote Alpaca Telescope Driver - an AlignmentMode or EquatorialSystem outside the ASCOM enumeration is a "
    "DriverException",
    "[remotealpaca][telescope][unit]") {
    Rig rig;
    rig.upstream.set("alignmentmode", "3");
    rig.upstream.set("equatorialsystem", "5");
    rig.connect();
    CHECK(alpaca_error_message([&] { (void)rig.driver->get_alignment_mode(); }, AlpacaError::DriverException) ==
          "Upstream AlignmentMode 3 is not an ASCOM AlignmentModes");
    CHECK(alpaca_error_message([&] { (void)rig.driver->get_equatorial_system(); }, AlpacaError::DriverException) ==
          "Upstream EquatorialSystem 5 is not an ASCOM EquatorialCoordinateType");
}

TEST_CASE("Remote Alpaca Telescope Driver - GuideRate writes both axes, and each axis's write only its own",
          "[remotealpaca][telescope][unit]") {
    Rig rig;
    rig.connect();
    auto& t = *rig.driver;
    t.set_guide_rate({0.003, 0.002});
    CHECK(t.get_guide_rate().ra == 0.003);
    CHECK(t.get_guide_rate().dec == 0.002);
    t.set_guide_rate_right_ascension(0.001);
    CHECK(t.get_guide_rate().ra == 0.001);
    CHECK(t.get_guide_rate().dec == 0.002);
    const auto puts = rig.upstream.puts();
    CHECK(std::count(puts.begin(), puts.end(), "guideraterightascension") == 2);
    CHECK(std::count(puts.begin(), puts.end(), "guideratedeclination") == 1);
    // The upstream holds them: the next Connect reads them back.
    t.set_connected(false);
    rig.connect();
    CHECK(t.get_guide_rate().ra == 0.001);
    CHECK(t.get_guide_rate().dec == 0.002);
}

TEST_CASE("Remote Alpaca Telescope Driver - a SideOfPier write is a slew: Slewing reads true until a poll",
          "[remotealpaca][telescope][unit]") {
    Rig rig;
    rig.connect();
    auto& t = *rig.driver;
    const int before = t.get_side_of_pier();
    t.set_side_of_pier(1 - before);
    CHECK(rig.upstream.calls("sideofpier") >= 1);
    CHECK(t.get_slewing());
    CHECK(t.get_side_of_pier() == before);  // the frame's, until the poll
    rig.poll();
    CHECK_FALSE(t.get_slewing());
    CHECK(t.get_side_of_pier() == 1 - before);
}

TEST_CASE("Remote Alpaca Telescope Driver - an upstream UTCDate error is served unchanged",
          "[remotealpaca][telescope][unit]") {
    Rig rig;
    rig.upstream.set_error("utcdate", 0x40B, "UTCDate has not been set");
    rig.connect();
    CHECK(alpaca_error_message([&] { (void)rig.driver->get_utc_date(); }, AlpacaError::InvalidOperation) ==
          kPrefix + "UTCDate has not been set");
}

TEST_CASE("Remote Alpaca Telescope Driver - a slew whose target read-back gets no reply leaves the targets held",
          "[remotealpaca][telescope][unit]") {
    Rig rig;
    std::atomic<bool> silent{false};
    rig.http.set_responder([&](const alpacacore::test::FakeHttpClient::Request& request) {
        if (silent.load() && request.method == "GET" &&
            request.url.find("/targetrightascension") != std::string::npos) {
            return alpacacore::util::HttpResponse{500, "", {}};
        }
        return rig.upstream.answer(request);
    });
    rig.connect();
    auto& t = *rig.driver;
    silent.store(true);
    CHECK(error_code_of([&] { t.slew_to_coordinates_async(3.0, 4.0); }) == 0);
    CHECK(t.get_slewing());
    // The Connect read no target (the upstream had none): still the upstream's error, not the slew's coordinates.
    require_alpaca_error([&] { (void)t.get_target_right_ascension(); }, AlpacaError::InvalidOperation);
    CHECK(t.get_link_fault().empty());
    silent.store(false);
    t.set_connected(false);
    rig.connect();
    CHECK(t.get_target_right_ascension() == 3.0);
}

TEST_CASE("Remote Alpaca Telescope link loss - a relink stop the upstream answers with an error counts as sent",
          "[remotealpaca][telescope][goto-safety]") {
    Rig rig;
    rig.upstream.hold_motion(true);
    rig.connect();
    rig.driver->slew_to_coordinates_async(10.0, 10.0);
    rig.lose();
    rig.upstream.set_put_error("abortslew", 0x40B, "AbortSlew refused");
    const std::size_t from = rig.upstream.puts().size();
    rig.connect();  // the error is an answer: the upstream heard the stop
    CHECK(rig.puts_from(from) == std::vector<std::string>{"connect", "abortslew", "moveaxis 0 0", "moveaxis 1 0"});
    // Sent: the next relink owes nothing.
    rig.driver->set_connected(false);
    rig.connect();
    CHECK(rig.upstream.calls("abortslew") == 1);
}

TEST_CASE("Remote Alpaca Telescope Disconnect - a jog stop the upstream answers with an error owes no relink stop",
          "[remotealpaca][telescope][goto-safety]") {
    Rig rig;
    std::atomic<bool> refuse_stops{false};
    rig.http.set_responder([&](const alpacacore::test::FakeHttpClient::Request& request) {
        if (refuse_stops.load() && request.method == "PUT" && request.url.find("/moveaxis") != std::string::npos) {
            return alpacacore::util::HttpResponse{
                200,
                R"({"ClientTransactionID":0,"ServerTransactionID":1,"ErrorNumber":1035,"ErrorMessage":"refused"})",
                {}};
        }
        return rig.upstream.answer(request);
    });
    rig.connect();
    rig.driver->move_axis(0, 2.0);
    refuse_stops.store(true);
    rig.driver->set_connected(false);
    CHECK(rig.upstream.axis_moving(0));  // the upstream answered the stop with an error
    refuse_stops.store(false);
    rig.connect();
    CHECK(rig.upstream.calls("abortslew") == 0);  // an answer is a stop heard: nothing owed
}

TEST_CASE("Remote Alpaca Telescope Disconnect - jog stops the command slot cannot start owe the relink stop",
          "[remotealpaca][telescope][goto-safety]") {
    Rig rig;
    rig.connect();
    rig.driver->move_axis(0, 2.0);
    // One start refused, the Disconnect's stops; the count lives as long as the driver's copy of the factory.
    auto refusals = std::make_shared<std::atomic<int>>(1);
    remote::seams_for_testing(*rig.driver).command_spawn.set([refusals](std::function<void()> body) {
        if (refusals->fetch_sub(1) > 0) {
            throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
        }
        return std::thread(std::move(body));
    });
    rig.driver->set_connected(false);
    CHECK_FALSE(rig.driver->get_connected());
    CHECK(rig.upstream.axis_moving(0));  // no stop went out
    rig.connect();
    CHECK(rig.upstream.calls("abortslew") == 1);
    CHECK_FALSE(rig.upstream.axis_moving(0));
}

// Falsified by: remotealpaca_telescope_driver.cpp:1118 the catch's `std::any_of(axis_moving_ ...)` replaced with true
// (a Disconnect whose stop command cannot start owes the relink stop with no axis moving).
TEST_CASE("Remote Alpaca Telescope Disconnect - jog stops the command slot cannot start owe nothing when no axis moves",
          "[remotealpaca][telescope][goto-safety]") {
    Rig rig;
    rig.connect();
    auto refusals = std::make_shared<std::atomic<int>>(1);
    remote::seams_for_testing(*rig.driver).command_spawn.set([refusals](std::function<void()> body) {
        if (refusals->fetch_sub(1) > 0) {
            throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
        }
        return std::thread(std::move(body));
    });
    rig.driver->set_connected(false);
    CHECK_FALSE(rig.driver->get_connected());
    rig.connect();
    CHECK(rig.upstream.calls("abortslew") == 0);
}

TEST_CASE("Remote Alpaca Telescope MoveAxis - a cap that cannot start stops the axis and fails the MoveAxis",
          "[remotealpaca][telescope][goto-safety]") {
    SECTION("the OS refuses the thread: DriverException") {
        Rig rig;
        rig.connect();
        remote::seams_for_testing(*rig.driver).move_axis_cap_spawn.set([](std::function<void()>) -> std::thread {
            throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
        });
        CHECK(alpaca_error_message([&] { rig.driver->move_axis(0, 2.0); }, AlpacaError::DriverException)
                  .rfind("MoveAxis: the cap on the move could not start, so the axis was stopped: ", 0) == 0);
        const auto puts = rig.upstream.puts();
        REQUIRE(puts.size() >= 2);
        CHECK(puts[puts.size() - 2] == "moveaxis 0 2");
        CHECK(puts.back() == "moveaxis 0 0");
        CHECK_FALSE(rig.upstream.axis_moving(0));
    }
    SECTION("a stop refused by the upstream or lost in transit keeps both failure reasons") {
        const bool refused = GENERATE(false, true);
        Rig rig;
        rig.http.set_responder([&](const alpacacore::test::FakeHttpClient::Request& request) {
            if (request.method == "PUT" && request.url.find("/moveaxis") != std::string::npos &&
                request.form_body.find("Rate=0&") != std::string::npos) {
                if (refused) {
                    return alpacacore::util::HttpResponse{
                        200, R"({"ErrorNumber":1035,"ErrorMessage":"stop refused"})", {}};
                }
                return alpacacore::util::HttpResponse{500, "", {}};
            }
            return rig.upstream.answer(request);
        });
        rig.connect();
        remote::seams_for_testing(*rig.driver).move_axis_cap_spawn.set([](std::function<void()>) -> std::thread {
            throw std::runtime_error("cap worker unavailable");
        });
        const auto message = alpaca_error_message([&] { rig.driver->move_axis(0, 2.0); }, AlpacaError::DriverException);
        CHECK(message.find("cap worker unavailable") != message.npos);
        CHECK(message.find(refused ? "stop refused" : "HTTP status 500") != message.npos);
        CHECK(message.find("the axis was stopped") == message.npos);
        CHECK(rig.upstream.axis_moving(0));
    }
    SECTION("the slot is being stopped: InvalidOperation, try again") {
        Rig rig;
        rig.connect();
        remote::seams_for_testing(*rig.driver).move_axis_cap_spawn.set([](std::function<void()>) -> std::thread {
            throw alpacacore::AlpacaException(
                "remotealpaca MoveAxis cap 0: the operations are being stopped; try again",
                AlpacaError::InvalidOperation);
        });
        require_alpaca_error([&] { rig.driver->move_axis(0, 2.0); }, AlpacaError::InvalidOperation);
        CHECK(rig.upstream.puts().back() == "moveaxis 0 0");
        CHECK_FALSE(rig.upstream.axis_moving(0));
    }
}

// Issue #3922: the emergency stop the upstream took ends this server's jog, so the Disconnect has no axis to stop.
TEST_CASE("Remote Alpaca Telescope MoveAxis - an axis the emergency stop halted is no longer this server's",
          "[remotealpaca][telescope][goto-safety]") {
    Rig rig;
    rig.connect();
    remote::seams_for_testing(*rig.driver).move_axis_cap_spawn.set([](const std::function<void()>&) -> std::thread {
        throw std::runtime_error("cap worker unavailable");
    });
    require_alpaca_error([&] { rig.driver->move_axis(0, 2.0); }, AlpacaError::DriverException);
    const auto stops = [&rig] {
        const auto puts = rig.upstream.puts();
        return std::count(puts.begin(), puts.end(), "moveaxis 0 0");
    };
    REQUIRE(stops() == 1);
    rig.driver->set_connected(false);
    CHECK(stops() == 1);
}

// The move's PUT and its best-effort stop both get no reply, and the cap cannot start either: the MoveAxis fails with
// the PUT's own error (the cap's refusal was logged and sent one more stop).
TEST_CASE("Remote Alpaca Telescope MoveAxis - a MoveAxis with no reply whose cap cannot start fails with its own error",
          "[remotealpaca][telescope][goto-safety]") {
    Rig rig;
    std::atomic<bool> lose_replies{false};
    rig.http.set_responder([&](const alpacacore::test::FakeHttpClient::Request& request) {
        const bool move = request.method == "PUT" && request.url.find("/moveaxis") != std::string::npos;
        if (lose_replies.load() && move) {
            if (request.form_body.find("Rate=0&") == std::string::npos) (void)rig.upstream.answer(request);
            return alpacacore::util::HttpResponse{500, "", {}};
        }
        return rig.upstream.answer(request);
    });
    rig.connect();
    remote::seams_for_testing(*rig.driver).move_axis_cap_spawn.set([](std::function<void()>) -> std::thread {
        throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
    });
    lose_replies.store(true);
    CHECK(alpaca_error_message([&] { rig.driver->move_axis(0, 1.5); }, AlpacaError::DriverException) ==
          kPrefix + "HTTP status 500 for moveaxis");
    lose_replies.store(false);
}

// Falsified by: remotealpaca_telescope_driver.cpp:1195 `code == AlpacaError::InvalidOperation` replaced with `!=` (the
// refused cap start logs INFO for the OS refusal and WARNING for a racing Disconnect, decision 0007 rule 9 reversed).
TEST_CASE("Remote Alpaca Telescope MoveAxis - a cap that cannot start logs a WARNING unless a Disconnect is joining it",
          "[remotealpaca][telescope][goto-safety]") {
    for (const bool racing : {false, true}) {
        INFO((racing ? "InvalidOperation" : "the OS refuses the thread"));
        Rig rig;
        rig.connect();
        std::mutex mutex;
        std::vector<alpacacore::logging::LogLevel> levels;
        alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Debug,
                                           [&](alpacacore::logging::LogLevel level, std::string_view message) {
                                               if (message.find("MoveAxis cap could not start") == message.npos) return;
                                               const std::lock_guard<std::mutex> lock(mutex);
                                               levels.push_back(level);
                                           });
        remote::seams_for_testing(*rig.driver).move_axis_cap_spawn.set([racing](std::function<void()>) -> std::thread {
            if (racing) {
                throw alpacacore::AlpacaException(
                    "remotealpaca MoveAxis cap 0: the operations are being stopped; try again",
                    AlpacaError::InvalidOperation);
            }
            throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
        });
        require_alpaca_error([&] { rig.driver->move_axis(0, 2.0); },
                             racing ? AlpacaError::InvalidOperation : AlpacaError::DriverException);
        const std::lock_guard<std::mutex> lock(mutex);
        CHECK(levels == std::vector<alpacacore::logging::LogLevel>{racing ? alpacacore::logging::LogLevel::Info
                                                                          : alpacacore::logging::LogLevel::Warn});
    }
}

namespace {

struct Command {
    const char* name;
    std::function<void(TelescopeDriver&)> run;
};

// One command per write-through in the driver.
const std::vector<Command>& commands() {
    static const std::vector<Command> all = {
        {"DoesRefraction", [](TelescopeDriver& d) { d.set_does_refraction(true); }},
        {"SlewSettleTime", [](TelescopeDriver& d) { d.set_slew_settle_time(3); }},
        {"SiteLatitude", [](TelescopeDriver& d) { d.set_site_latitude(10.0); }},
        {"SiteLongitude", [](TelescopeDriver& d) { d.set_site_longitude(10.0); }},
        {"SiteElevation", [](TelescopeDriver& d) { d.set_site_elevation(10.0); }},
        {"TrackingRate", [](TelescopeDriver& d) { d.set_tracking_rate(1); }},
        {"RightAscensionRate", [](TelescopeDriver& d) { d.set_right_ascension_rate(0.1); }},
        {"DeclinationRate", [](TelescopeDriver& d) { d.set_declination_rate(0.1); }},
        {"GuideRateRightAscension", [](TelescopeDriver& d) { d.set_guide_rate_right_ascension(0.002); }},
        {"GuideRateDeclination", [](TelescopeDriver& d) { d.set_guide_rate_declination(0.002); }},
        {"GuideRate", [](TelescopeDriver& d) { d.set_guide_rate({0.002, 0.002}); }},
        {"TargetRightAscension", [](TelescopeDriver& d) { d.set_target_right_ascension(3.0); }},
        {"TargetDeclination", [](TelescopeDriver& d) { d.set_target_declination(3.0); }},
        {"UTCDate", [](TelescopeDriver& d) { d.set_utc_date(std::chrono::system_clock::time_point{}); }},
        {"Tracking", [](TelescopeDriver& d) { d.set_tracking(false); }},
        {"SideOfPier", [](TelescopeDriver& d) { d.set_side_of_pier(1); }},
        {"DestinationSideOfPier", [](TelescopeDriver& d) { (void)d.get_destination_side_of_pier(3.0, 3.0); }},
        {"PulseGuide", [](TelescopeDriver& d) { d.pulse_guide(0, 100); }},
        {"SlewToCoordinatesAsync", [](TelescopeDriver& d) { d.slew_to_coordinates_async(3.0, 3.0); }},
        {"Unpark", [](TelescopeDriver& d) { d.unpark(); }},
        {"SyncToCoordinates", [](TelescopeDriver& d) { d.sync_to_coordinates(3.0, 3.0); }},
        {"SyncToTarget", [](TelescopeDriver& d) { d.sync_to_target(); }},
        {"SyncToAltAz", [](TelescopeDriver& d) { d.sync_to_alt_az(30.0, 30.0); }},
    };
    return all;
}

}  // namespace

// The frame passes the loss bound while the upstream holds a command's PUT, and a getter finds the loss: the command
// the upstream took still succeeds, and the link stays lost. The poll is paused, so only the getter's latch says so.
// Falsified by: remotealpaca_telescope_driver.cpp:248 get_connected()'s `&& !proxy_.link_lost()` removed (the client
// still reads Connected true on the lost link).
TEST_CASE("Remote Alpaca Telescope Driver - a link lost during a command's PUT stays lost after it",
          "[remotealpaca][telescope][unit]") {
    for (const Command& command : commands()) {
        INFO(command.name);
        Rig rig;
        rig.connect();
        rig.driver->set_target_right_ascension(5.0);
        rig.driver->set_target_declination(20.0);
        remote::set_poll_paused_for_testing(*rig.driver, true);
        std::atomic<bool> armed{true};
        rig.upstream.set_call_hook([&] {
            if (!armed.exchange(false)) return;
            rig.clock.advance(alpacacore::util::kLinkStalenessBound);
            CHECK(alpacacore::test::error_code_of([&] { (void)rig.driver->get_tracking(); }) ==
                  AlpacaError::NotConnected);
        });
        CHECK(alpacacore::test::error_code_of([&] { command.run(*rig.driver); }) == 0);
        CHECK_FALSE(armed.load());
        CHECK_FALSE(rig.driver->get_connected());
        CHECK(rig.driver->get_link_fault() == "no answer for 30 s");
        require_alpaca_error([&] { (void)rig.driver->get_tracking(); }, AlpacaError::NotConnected);
    }
}

// Falsified by: remotealpaca_telescope_driver.cpp:564 Tracking written through before the PUT (the client reads
// Tracking false on a mount that still tracks).
TEST_CASE("Remote Alpaca Telescope Driver - a command with no reply is a DriverException and writes nothing through",
          "[remotealpaca][telescope][unit]") {
    for (const Command& command : commands()) {
        INFO(command.name);
        Rig rig;
        rig.connect();
        rig.driver->set_target_right_ascension(5.0);
        rig.driver->set_target_declination(20.0);
        const auto state = [&rig] {
            const auto& d = *rig.driver;
            return std::make_tuple(d.get_tracking(), d.get_slewing(), d.get_is_pulse_guiding(), d.get_right_ascension(),
                                   d.get_altitude(), d.get_target_right_ascension(), d.get_target_declination(),
                                   d.get_tracking_rate(), d.get_site_latitude());
        };
        const auto before = state();
        rig.http.fail_next(1);
        require_alpaca_error([&] { command.run(*rig.driver); }, AlpacaError::DriverException);
        CHECK(rig.driver->get_connected());
        CHECK(rig.driver->get_link_fault().empty());
        CHECK(state() == before);
    }
}

#ifdef ALPACACORE_ENABLE_SYNSCAN
TEST_CASE("Remote Alpaca Telescope Driver - the test seams refuse another vendor's driver",
          "[remotealpaca][telescope][unit][test-seams]") {
    alpacacore::vendor::synscan::ConnectionInfo connection;
    connection.type = alpacacore::vendor::synscan::ConnectionType::Serial;
    connection.port_path = "/dev/null";
    auto other = alpacacore::vendor::synscan::create_synscan_telescope(
        0, connection, alpacacore::vendor::synscan::SynScanVersion::Auto);
    CHECK_THROWS_AS(alpacacore::vendor::remotealpaca::seams_for_testing(*other), std::bad_cast);
}
#endif
