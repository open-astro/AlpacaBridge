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

// Bisque getters and DeviceState served from the polled snapshot (decision 0010, Bisque adoption; link-loss policy of
// decision 0009). The driver runs on a FakeTaskClock, so its status poll runs only when a case advances the clock (or
// steps it through the test seam), and the fake TheSkyX answers on the wall clock after an injected latency per
// transaction: a getter that asked TheSkyX would pay it and show in the transaction count.

#include <alpacacore/telescope_driver.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/link_health.h>
#include <alpacacore/vendor/bisque/bisque_telescope_driver.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <ctime>
#include <functional>
#include <future>
#include <memory>
#include <string>
#include <thread>
#include <variant>

#include "catch2_compat.h"
#include "concurrency_stress.h"
#include "driver_rig.h"
#include "fake_bisque_mount.h"
#include "fake_mount_server.h"
#include "fake_task_clock.h"

namespace {

namespace bq = alpacacore::vendor::bisque;
using alpacacore::test::FakeTaskClock;
using std::chrono::milliseconds;
using std::chrono::seconds;

constexpr auto kLatency = milliseconds(100);
// Longer than the Latch's 20 s cap, so a read PositionReadHold holds ends at the cap, never at a driver timeout.
constexpr int kHeldReadTimeoutMs = 30000;

bq::ConnectionInfo loopback(int port, int timeout_ms = 300) {
    bq::ConnectionInfo info;
    info.host = "127.0.0.1";
    info.tcp_port = port;
    info.response_timeout_ms = timeout_ms;
    return info;
}

// A connected driver on a FakeTaskClock over the stateful TheSkyX fake. The poll is paused: a case steps it.
struct Rig {
    alpacacore::test::FakeBisqueMount mount;
    FakeTaskClock clock;
    alpacacore::test::FakeMountServer server{mount.responder()};
    std::unique_ptr<alpacacore::TelescopeDriver> driver;

    explicit Rig(int timeout_ms = 300) {
        REQUIRE(server.ok());
        driver = bq::create_bisque_telescope(0, loopback(server.port(), timeout_ms), clock);
        REQUIRE_NOTHROW(driver->set_connected(true));
        bq::set_status_poll_paused_for_testing(*driver, true);
    }
    ~Rig() { driver->set_connected(false); }
    bool poll() { return bq::poll_status_now_for_testing(*driver); }
};

// #2410: after TheSkyX reports a synchronous slew complete, its landing gate sleeps 500 ms on the task clock before
// the second position read. Steps the clock while a slewing thread runs, until `done`.
void step_clock_until(FakeTaskClock& clock, const std::atomic<bool>& done) {
    const auto deadline = std::chrono::steady_clock::now() + seconds(30);
    while (!done && std::chrono::steady_clock::now() < deadline) {
        if (clock.wait_for_waiters(1, milliseconds(50))) {
            clock.advance(milliseconds(500));
            clock.wait_for_woken_settled(seconds(2));
        }
    }
}

bool has_entry(const alpacacore::TelescopeDriver& driver, const std::string& name) {
    for (const auto& entry : driver.get_device_state()) {
        if (entry.name == name) return true;
    }
    return false;
}

// Holds every GetRaDec in the fake, while the driver holds its wire lock for the exchange, until release() or the
// Latch's 20 s cap; `ended` is set before the held reply goes out. A getter that waits on the wire (the wire lock, or
// a mutex_ held across the exchange) returns only after that, so `ended` still false once it returned proves it did
// not wait, at any runner speed. Use with a Rig(kHeldReadTimeoutMs), whose reply timeout outlasts the cap.
struct PositionReadHold {
    alpacacore::test::FakeBisqueMount& mount;
    alpacacore::test::Latch latch;
    std::atomic<bool> ended{false};
    explicit PositionReadHold(alpacacore::test::FakeBisqueMount& m) : mount(m) {
        mount.on_position_read = [this] {
            latch.block();
            ended = true;
        };
    }
    // The case joins every exchange the hold reached (tick.get(), the pulse end) before this runs.
    ~PositionReadHold() {
        latch.release();
        mount.on_position_read = nullptr;
    }
};

using alpacacore::test::parse_timestamp;
using alpacacore::test::time_stamp_of;
using alpacacore::test::timed;

}  // namespace

TEST_CASE("Bisque UTCDate - remote clock is seeded and advances without getter I/O",
          "[bisque][telescope][snapshot][utcdate]") {
    Rig rig;
    const auto remote = std::chrono::system_clock::time_point(milliseconds(946684800123));
    REQUIRE(rig.mount.utc_reads == 1);
    CHECK(rig.driver->get_utc_date() == remote);
    const int before = rig.mount.transactions;
    rig.clock.advance(milliseconds(5500));
    CHECK(rig.driver->get_utc_date() == remote + milliseconds(5500));
    CHECK(rig.mount.transactions == before);
    CHECK(has_entry(*rig.driver, "UTCDate"));

    rig.mount.utc_millis = 978307199999;  // Remote clock step to 2000-12-31 23:59:59.999 UTC.
    REQUIRE(rig.poll());
    rig.clock.advance(milliseconds(2));
    CHECK(rig.driver->get_utc_date() == std::chrono::system_clock::time_point(milliseconds(978307200001)));
}

TEST_CASE("Bisque UTCDate - unavailable mode clears time across polls and reconnects",
          "[bisque][telescope][snapshot][utcdate]") {
    using alpacacore::test::require_alpaca_error;
    Rig rig;
    rig.mount.use_computer_clock = false;
    REQUIRE(rig.poll());
    const int before = rig.mount.transactions;
    require_alpaca_error([&] { (void)rig.driver->get_utc_date(); }, alpacacore::AlpacaError::InvalidOperation);
    CHECK_FALSE(has_entry(*rig.driver, "UTCDate"));
    CHECK(rig.driver->get_right_ascension() == 5.5);
    CHECK(rig.driver->get_tracking());
    CHECK(rig.mount.transactions == before);

    rig.driver->set_connected(false);
    require_alpaca_error([&] { (void)rig.driver->get_utc_date(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { rig.driver->set_utc_date({}); }, alpacacore::AlpacaError::NotConnected);
    REQUIRE_NOTHROW(rig.driver->set_connected(true));
    require_alpaca_error([&] { (void)rig.driver->get_utc_date(); }, alpacacore::AlpacaError::InvalidOperation);
    rig.mount.use_computer_clock = true;
    rig.mount.utc_millis = 978307200456;
    REQUIRE(rig.poll());
    CHECK(rig.driver->get_utc_date() == std::chrono::system_clock::time_point(milliseconds(978307200456)));
    rig.driver->set_connected(false);
    rig.mount.reject_connection = true;
    require_alpaca_error([&] { rig.driver->set_connected(true); }, alpacacore::AlpacaError::DriverException);
    require_alpaca_error([&] { (void)rig.driver->get_utc_date(); }, alpacacore::AlpacaError::NotConnected);
    rig.mount.reject_connection = false;
    rig.mount.use_computer_clock = false;
    rig.driver->set_connected(true);
    require_alpaca_error([&] { (void)rig.driver->get_utc_date(); }, alpacacore::AlpacaError::InvalidOperation);
}

TEST_CASE("Bisque UTCDate - bad remote replies retain errors and a good poll recovers",
          "[bisque][telescope][snapshot][utcdate]") {
    using alpacacore::test::require_alpaca_error;
    alpacacore::test::FakeBisqueMount mount;
    FakeTaskClock clock;
    const std::string bad[] = {"",      "OK",     "946684800123junk",    "NaN",           "Infinity",
                               "1.5",   "1e12",   "9223372036854775808", "9223372036855", "-9223372036855",
                               "error", "timeout"};
    std::atomic<int> reply_index{-1};
    alpacacore::test::FakeMountServer server([&](const std::string& command) {
        const auto normal = mount.responder()(command);
        const int index = reply_index;
        if (command.find("new Date().getTime()") != std::string::npos && index >= 0) {
            if (bad[index] == "error") return std::string("|Time query failed. Error = 1.#");
            if (bad[index] == "timeout") return std::string{};
            return "|No error. Error = 0." + bad[index] + "#";
        }
        return normal;
    });
    REQUIRE(server.ok());
    auto driver = bq::create_bisque_telescope(0, loopback(server.port()), clock);
    REQUIRE_NOTHROW(driver->set_connected(true));
    bq::set_status_poll_paused_for_testing(*driver, true);
    for (int i = 0; i < static_cast<int>(std::size(bad)); ++i) {
        CAPTURE(bad[i]);
        driver->set_connected(false);
        reply_index = i;
        REQUIRE_NOTHROW(driver->set_connected(true));
        require_alpaca_error([&] { (void)driver->get_utc_date(); }, alpacacore::AlpacaError::DriverException);
        CHECK(driver->get_connected());
        CHECK(driver->get_right_ascension() == 5.5);
        CHECK_FALSE(has_entry(*driver, "UTCDate"));
        reply_index = -1;
        REQUIRE(bq::poll_status_now_for_testing(*driver));
        const auto anchor = std::chrono::system_clock::time_point(milliseconds(mount.utc_millis));
        CHECK(driver->get_utc_date() == anchor);
        clock.advance(milliseconds(1500));
        reply_index = i;
        REQUIRE(bq::poll_status_now_for_testing(*driver));
        CHECK(driver->get_utc_date() == anchor + milliseconds(1500));
        CHECK(has_entry(*driver, "UTCDate"));
        reply_index = -1;
        REQUIRE(bq::poll_status_now_for_testing(*driver));
        CHECK(driver->get_utc_date() == anchor);
    }
}

TEST_CASE("Bisque UTCDate - elapsed time cannot overflow a remote timestamp at the clock limit",
          "[bisque][telescope][snapshot][utcdate]") {
    Rig rig;
    rig.mount.utc_millis = std::chrono::duration_cast<milliseconds>(std::chrono::system_clock::duration::max()).count();
    REQUIRE(rig.poll());
    CHECK_NOTHROW(rig.driver->get_utc_date());
    rig.clock.advance(milliseconds(1));
    alpacacore::test::require_alpaca_error([&] { (void)rig.driver->get_utc_date(); },
                                           alpacacore::AlpacaError::DriverException);
}

TEST_CASE("Bisque UTCDate - elapsed time starts at the time reply before remaining telemetry",
          "[bisque][telescope][snapshot][utcdate]") {
    alpacacore::test::FakeBisqueMount mount;
    FakeTaskClock clock;
    alpacacore::test::FakeMountServer server([&](const std::string& command) {
        if (command.find("GetAzAlt") != std::string::npos) clock.advance(seconds(3));
        return mount.responder()(command);
    });
    REQUIRE(server.ok());
    auto driver = bq::create_bisque_telescope(0, loopback(server.port()), clock);
    REQUIRE_NOTHROW(driver->set_connected(true));
    bq::set_status_poll_paused_for_testing(*driver, true);
    CHECK(driver->get_utc_date() == std::chrono::system_clock::time_point(milliseconds(mount.utc_millis)) + seconds(3));
}

TEST_CASE("Bisque UTCDate - held time reply cannot block getters or overwrite a newer transition",
          "[bisque][telescope][snapshot][utcdate]") {
    using alpacacore::test::require_alpaca_error;
    alpacacore::test::FakeBisqueMount mount;
    FakeTaskClock clock;
    std::atomic<bool> hold{false};
    std::promise<void> entered, release;
    auto entered_future = entered.get_future();
    auto released = release.get_future().share();
    alpacacore::test::FakeMountServer server([&](const std::string& command) {
        const auto reply = mount.responder()(command);
        if (command.find("new Date().getTime()") != std::string::npos && hold.exchange(false)) {
            entered.set_value();
            released.wait_for(seconds(3));  // Bound teardown even if an assertion fails.
        }
        return reply;
    });
    REQUIRE(server.ok());
    auto driver = bq::create_bisque_telescope(0, loopback(server.port(), 5000), clock);
    driver->set_connected(true);
    bq::set_status_poll_paused_for_testing(*driver, true);
    const auto original = driver->get_utc_date();
    driver->slew_to_coordinates_async(6.0, 10.0);
    mount.utc_millis = 978307200456;
    hold = true;
    auto poll = std::async(std::launch::async, [&] { return bq::poll_status_now_for_testing(*driver); });
    REQUIRE(entered_future.wait_for(seconds(2)) == std::future_status::ready);
    CHECK(timed([&] { CHECK(driver->get_utc_date() == original); }) < milliseconds(500));
    SECTION("abort invalidates the in-flight sample") {
        std::atomic<bool> stopping{false};
        bq::seams_for_testing(*driver).stopping.set([&] { stopping = true; });
        auto abort = std::async(std::launch::async, [&] { driver->abort_slew(); });
        CHECK(alpacacore::test::wait_until([&] { return stopping.load(); }, seconds(2)));
        release.set_value();
        poll.get();
        abort.get();
        bq::seams_for_testing(*driver).stopping.set(nullptr);
        CHECK(driver->get_utc_date() == original);
        return;
    }
    SECTION("disconnect discards the sample before an unavailable reconnect") {
        auto disconnect = std::async(std::launch::async, [&] { driver->set_connected(false); });
        const auto deadline = std::chrono::steady_clock::now() + seconds(2);
        while (driver->get_connected() && std::chrono::steady_clock::now() < deadline) std::this_thread::yield();
        CHECK_FALSE(driver->get_connected());
        require_alpaca_error([&] { (void)driver->get_utc_date(); }, alpacacore::AlpacaError::NotConnected);
        release.set_value();
        poll.get();
        disconnect.get();
        mount.use_computer_clock = false;
        driver->set_connected(true);
        require_alpaca_error([&] { (void)driver->get_utc_date(); }, alpacacore::AlpacaError::InvalidOperation);
    }
}

// Falsified by: bisque_telescope_driver.cpp, probe(): hold mutex_ across sample_frame(), so every getter waits for
// the held read.
TEST_CASE("Bisque snapshot - getters and DeviceState make no TheSkyX transaction at 100 ms per transaction",
          "[bisque][telescope][snapshot]") {
    Rig rig(kHeldReadTimeoutMs);
    rig.mount.latency_ms = static_cast<int>(kLatency.count());
    // A tick holds the wire lock in its position read for the whole case: a getter that asked TheSkyX, or waited for
    // the wire, could not return before the hold ends.
    PositionReadHold hold(rig.mount);
    auto tick = std::async(std::launch::async, [&] { return rig.poll(); });
    REQUIRE(hold.latch.wait_entered());
    const int before = rig.mount.transactions.load();

    const std::pair<const char*, std::function<void()>> reads[] = {
        {"Altitude", [&] { (void)rig.driver->get_altitude(); }},
        {"Azimuth", [&] { (void)rig.driver->get_azimuth(); }},
        {"RightAscension", [&] { (void)rig.driver->get_right_ascension(); }},
        {"Declination", [&] { (void)rig.driver->get_declination(); }},
        {"Tracking", [&] { (void)rig.driver->get_tracking(); }},
        {"SideOfPier", [&] { (void)rig.driver->get_side_of_pier(); }},
        {"Slewing", [&] { (void)rig.driver->get_slewing(); }},
        {"AtPark", [&] { (void)rig.driver->get_at_park(); }},
        {"AtHome", [&] { (void)rig.driver->get_at_home(); }},
        {"IsPulseGuiding", [&] { (void)rig.driver->get_is_pulse_guiding(); }},
        {"UTCDate", [&] { (void)rig.driver->get_utc_date(); }},
        {"DeviceState", [&] { (void)rig.driver->get_device_state(); }},
    };
    for (const auto& [name, read] : reads) {
        CAPTURE(name);
        read();
        CHECK_FALSE(hold.ended.load());
        CHECK(rig.mount.transactions.load() == before);
    }
    hold.latch.release();
    CHECK(tick.get());
    // DeviceState drops a getter that throws, so a read that quietly failed would still be fast: name what must be in
    // it.
    for (const char* name :
         {"RightAscension", "Declination", "Altitude", "Azimuth", "SideOfPier", "Slewing", "Tracking", "TimeStamp"}) {
        CAPTURE(name);
        CHECK(has_entry(*rig.driver, name));
    }
}

TEST_CASE("Bisque snapshot - a setter's value is read back at once and a stale poll does not undo it",
          "[bisque][telescope][snapshot]") {
    Rig rig;
    REQUIRE(rig.driver->get_tracking());

    // Tracking: TheSkyX still answers 1 (the fake ignores the command), so a read that reached it would say true.
    rig.driver->set_tracking(false);
    CHECK_FALSE(rig.driver->get_tracking());
    rig.driver->set_tracking(true);
    CHECK(rig.driver->get_tracking());

    // A poll that sampled before the write must not replace it: the write lands while the tick is between exchanges.
    rig.mount.latency_ms = static_cast<int>(kLatency.count());
    const int before = rig.mount.transactions.load();
    std::thread tick([&] { rig.poll(); });
    while (rig.mount.transactions.load() == before) std::this_thread::sleep_for(milliseconds(1));
    rig.driver->set_tracking(false);
    tick.join();
    CHECK_FALSE(rig.driver->get_tracking());
    rig.mount.latency_ms = 0;

    // The next tick measures the mount again.
    CHECK(rig.poll());
    CHECK(rig.driver->get_tracking());

    // The other values ConformU writes and reads back are driver state, served without TheSkyX: read back at once.
    rig.driver->set_target_right_ascension(7.25);
    rig.driver->set_target_declination(-12.5);
    CHECK(rig.driver->get_target_right_ascension() == 7.25);
    CHECK(rig.driver->get_target_declination() == -12.5);
    alpacacore::GuideRate rate{};
    rate.ra = 0.002;
    rate.dec = 0.001;
    rig.driver->set_guide_rate(rate);
    CHECK(rig.driver->get_guide_rate().ra == 0.002);
    CHECK(rig.driver->get_guide_rate().dec == 0.001);
    rig.driver->set_slew_settle_time(3);
    CHECK(rig.driver->get_slew_settle_time() == 3);
    rig.driver->set_tracking_rate(0);
    CHECK(rig.driver->get_tracking_rate() == 0);
    rig.driver->set_site_latitude(-33.856784);
    rig.driver->set_site_longitude(151.215297);
    rig.driver->set_site_elevation(42.0);
    CHECK(rig.driver->get_site_latitude() == -33.856784);
    CHECK(rig.driver->get_site_longitude() == 151.215297);
    CHECK(rig.driver->get_site_elevation() == 42.0);
}

TEST_CASE("Bisque snapshot - a sync, a slew start and an abort are read back at once",
          "[bisque][telescope][snapshot]") {
    Rig rig;
    rig.driver->sync_to_coordinates(5.6, 21.0);  // within the 5 deg sync bound of the fake's RA 5.5 h, Dec 20 (#2410)
    CHECK(rig.driver->get_right_ascension() == 5.6);
    CHECK(rig.driver->get_declination() == 21.0);

    rig.mount.slew_polls_needed = 100000;
    rig.driver->slew_to_coordinates_async(5.0, 10.0);
    CHECK(rig.driver->get_slewing());
    rig.driver->abort_slew();
    CHECK(alpacacore::test::slewing_ends_verified(*rig.driver, rig.clock));
}

TEST_CASE("Bisque snapshot - an async slew publishes the landed position at its end and clears Slewing once landed",
          "[bisque][telescope][snapshot]") {
    Rig rig;
    rig.mount.land_on_target = true;
    rig.mount.slew_polls_needed = 0;
    rig.driver->slew_to_coordinates_async(5.0, 10.0);
    rig.clock.advance(seconds(9));  // past the 8 s force window

    // While the window held, no frame measured the landing: the position is the old one and Slewing is true.
    CHECK(rig.driver->get_right_ascension() == 5.5);
    CHECK(rig.driver->get_slewing());

    CHECK(rig.poll());
    CHECK(rig.driver->get_right_ascension() == 5.0);
    CHECK(rig.driver->get_declination() == 10.0);
    // #2410: the landing gate needs a second read 500 ms or more later that agrees, so the next tick clears Slewing.
    CHECK(rig.driver->get_slewing());
    rig.clock.advance(seconds(1));
    CHECK(rig.poll());
    CHECK_FALSE(rig.driver->get_slewing());
}

TEST_CASE("Bisque snapshot - DeviceState TimeStamp is when the poll measured, not when it was asked",
          "[bisque][telescope][snapshot]") {
    Rig rig;
    auto stamp = parse_timestamp(time_stamp_of(*rig.driver));
    CHECK(std::abs(std::chrono::duration<double>(std::chrono::system_clock::now() - stamp).count()) < 1.0);

    // The poll is paused while the task clock moves on 5 s (inside the 30 s bound, no fault latched): the stamp keeps
    // the age of the frame.
    rig.clock.advance(seconds(5));
    REQUIRE(rig.driver->get_connected());
    stamp = parse_timestamp(time_stamp_of(*rig.driver));
    const double age = std::chrono::duration<double>(std::chrono::system_clock::now() - stamp).count();
    CHECK(age > 4.5);
    CHECK(age < 5.5);
}

TEST_CASE("Bisque snapshot - past the staleness bound DeviceState is empty with no TimeStamp and a relink recovers",
          "[bisque][telescope][snapshot]") {
    Rig rig;
    CHECK(has_entry(*rig.driver, "TimeStamp"));

    rig.mount.mute = true;
    for (int i = 0; i < 3; ++i) CHECK(rig.poll());
    CHECK_FALSE(rig.driver->get_link_fault().empty());
    CHECK(rig.driver->get_connected());  // a young fault keeps Connected
    alpacacore::test::require_alpaca_error([&] { (void)rig.driver->get_utc_date(); },
                                           alpacacore::AlpacaError::DriverException);
    alpacacore::test::require_alpaca_error([&] { rig.driver->set_utc_date({}); },
                                           alpacacore::AlpacaError::DriverException);
    try {
        (void)rig.driver->get_right_ascension();
        FAIL("a faulted link must refuse the read");
    } catch (const alpacacore::AlpacaException& e) {
        CHECK(e.error_code() == alpacacore::AlpacaError::DriverException);
        CHECK(std::string(e.what()).find("communications compromised") != std::string::npos);
    }

    rig.clock.advance(alpacacore::util::kLinkStalenessBound + seconds(1));
    CHECK_FALSE(rig.poll());  // the poll body ends: the link is lost
    CHECK_FALSE(rig.driver->get_connected());
    alpacacore::test::require_alpaca_error([&] { (void)rig.driver->get_utc_date(); },
                                           alpacacore::AlpacaError::NotConnected);
    CHECK_FALSE(
        rig.driver->get_link_fault().empty());  // decision 0009 point 5: the text stays until Connect/Disconnect
    CHECK(rig.driver->get_device_state().empty());
    CHECK_FALSE(has_entry(*rig.driver, "TimeStamp"));
    try {
        (void)rig.driver->get_right_ascension();
        FAIL("a lost link must refuse the read");
    } catch (const alpacacore::AlpacaException& e) {
        CHECK(e.error_code() == alpacacore::AlpacaError::NotConnected);
    }
    rig.mount.mute = false;

    // Decision 0009 point 4: Connected=true against a lost link relinks; it is not the idempotent no-op.
    rig.driver->set_connected(true);
    CHECK(rig.driver->get_connected());
    CHECK(rig.driver->get_right_ascension() == 5.5);
    CHECK(rig.driver->get_link_fault().empty());
    bq::set_status_poll_paused_for_testing(*rig.driver, true);
    CHECK(rig.driver->get_utc_date() == std::chrono::system_clock::time_point(milliseconds(rig.mount.utc_millis)));

    // The async route relinks too: it is not the idempotent no-op either.
    rig.mount.mute = true;
    for (int i = 0; i < 3; ++i) rig.poll();
    rig.clock.advance(alpacacore::util::kLinkStalenessBound + seconds(1));
    rig.poll();
    REQUIRE_FALSE(rig.driver->get_connected());
    rig.mount.mute = false;
    rig.driver->connect();
    CHECK(alpacacore::test::settle_connected(*rig.driver, true, seconds(10)));
    CHECK(rig.driver->get_connected());
    CHECK(rig.driver->get_right_ascension() == 5.5);
    bq::set_status_poll_paused_for_testing(*rig.driver, true);
}

// Falsified by: bisque_telescope_driver.cpp: delete the link_lost_at_.note(clock_.now()) call in the poll's on_lost (no
// stamp at the loss), and the link_lost_at_.consume() call in set_connected()'s connect branch (the stamp outlives the
// relink).
TEST_CASE("Bisque telescope - a lost link is stamped once on the task clock and the next Connect clears it",
          "[bisque][telescope][snapshot][link-lost]") {
    Rig rig;
    const auto lose_link = [&rig] {
        rig.mount.mute = true;
        for (int i = 0; i < 3; ++i) rig.poll();
        rig.clock.advance(alpacacore::util::kLinkStalenessBound + seconds(1));
        const auto lost_at = rig.clock.now();
        REQUIRE_FALSE(rig.poll());
        return lost_at;
    };
    const auto relink = [&rig] {
        rig.mount.mute = false;
        rig.driver->set_connected(true);
        REQUIRE(rig.driver->get_connected());
        bq::set_status_poll_paused_for_testing(*rig.driver, true);
    };

    CHECK_FALSE(bq::consume_link_lost_at_for_testing(*rig.driver).has_value());  // a young link has no stamp

    // The loss is stamped; the Connect that relinks consumes it.
    lose_link();
    rig.clock.advance(seconds(5));
    rig.poll();
    relink();
    CHECK_FALSE(bq::consume_link_lost_at_for_testing(*rig.driver).has_value());

    // The first detection wins: a later poll while lost does not move the stamp.
    const auto lost_at = lose_link();
    rig.clock.advance(seconds(5));
    rig.poll();
    CHECK(bq::consume_link_lost_at_for_testing(*rig.driver) == lost_at);
    CHECK_FALSE(bq::consume_link_lost_at_for_testing(*rig.driver).has_value());
}

TEST_CASE("Bisque snapshot - own-state reads refuse on a faulted link and TrackingRate needs a connection",
          "[bisque][telescope][snapshot]") {
    Rig rig;
    rig.mount.mute = true;
    for (int i = 0; i < 3; ++i) rig.poll();
    REQUIRE_FALSE(rig.driver->get_link_fault().empty());
    REQUIRE(rig.driver->get_connected());
    auto& d = *rig.driver;
    auto refused = [](auto&& read) {
        alpacacore::test::require_alpaca_error([&] { (void)read(); }, alpacacore::AlpacaError::DriverException);
    };
    refused([&] { return d.get_at_home(); });
    refused([&] { return d.get_at_park(); });
    refused([&] { return d.get_slewing(); });
    refused([&] { return d.get_is_pulse_guiding(); });
    refused([&] { return d.get_target_right_ascension(); });
    refused([&] { return d.get_target_declination(); });
    refused([&] { return d.get_declination_rate(); });
    refused([&] { return d.get_right_ascension_rate(); });
    refused([&] { return d.get_tracking(); });  // control: already refused
    refused([&] { return d.get_tracking_rate(); });
    refused([&] { return d.get_guide_rate(); });

    rig.mount.mute = false;
    d.set_connected(false);
    alpacacore::test::require_alpaca_error([&] { (void)d.get_tracking_rate(); }, alpacacore::AlpacaError::NotConnected);
    alpacacore::test::require_alpaca_error([&] { (void)d.get_guide_rate(); }, alpacacore::AlpacaError::NotConnected);
    alpacacore::test::require_alpaca_error([&] { d.set_tracking_rate(0); }, alpacacore::AlpacaError::NotConnected);
    // InvalidValue precedes the connection check.
    alpacacore::test::require_alpaca_error([&] { d.set_tracking_rate(1); }, alpacacore::AlpacaError::InvalidValue);
}

TEST_CASE("Bisque snapshot - writes refuse on a faulted link, send nothing and keep the stored value",
          "[bisque][telescope][snapshot]") {
    Rig rig;
    auto& d = *rig.driver;
    d.set_target_right_ascension(3.5);
    d.set_target_declination(12.0);
    alpacacore::GuideRate guide{0.002, 0.001};
    d.set_guide_rate(guide);
    rig.mount.mute = true;
    for (int i = 0; i < 3; ++i) rig.poll();
    REQUIRE_FALSE(d.get_link_fault().empty());
    REQUIRE(d.get_connected());
    const int wire = rig.mount.transactions.load();
    auto refused = [](auto&& write) {
        alpacacore::test::require_alpaca_error([&] { write(); }, alpacacore::AlpacaError::DriverException);
    };
    refused([&] { d.set_tracking(false); });
    refused([&] { d.set_tracking_rate(0); });
    refused([&] { d.set_guide_rate({0.003, 0.003}); });
    refused([&] { d.set_target_right_ascension(7.0); });
    refused([&] { d.set_target_declination(-5.0); });
    refused([&] { d.find_home(); });
    refused([&] { d.park(); });
    refused([&] { d.unpark(); });
    refused([&] { d.set_park(); });
    refused([&] { d.pulse_guide(0, 100); });
    refused([&] { d.slew_to_coordinates(1.0, 1.0); });
    refused([&] { d.slew_to_coordinates_async(1.0, 1.0); });
    refused([&] { d.slew_to_target(); });
    refused([&] { d.slew_to_target_async(); });
    refused([&] { d.sync_to_coordinates(1.0, 1.0); });
    refused([&] { d.sync_to_target(); });
    refused([&] { d.move_axis(0, 128 * 15.0411 / 3600.0); });
    // InvalidValue validation still comes first.
    alpacacore::test::require_alpaca_error([&] { d.set_target_declination(95.0); },
                                           alpacacore::AlpacaError::InvalidValue);
    CHECK(rig.mount.transactions.load() == wire);
    CHECK(rig.mount.slew_commands.load() == 0);
    CHECK(rig.mount.park_commands.load() == 0);

    // One good reply recovers: the stored values survived the fault and the refused writes.
    rig.mount.mute = false;
    REQUIRE(rig.poll());
    CHECK(d.get_target_right_ascension() == 3.5);
    CHECK(d.get_target_declination() == 12.0);
    CHECK(d.get_guide_rate().ra == 0.002);
    CHECK_FALSE(d.get_at_park());
    CHECK_FALSE(d.get_slewing());
    CHECK(d.get_declination_rate() == 0.0);
    CHECK(d.get_tracking_rate() == 0);
}

TEST_CASE("Bisque snapshot - a reply clears a latched fault without a reconnect", "[bisque][telescope][snapshot]") {
    Rig rig;
    rig.mount.mute = true;
    for (int i = 0; i < 3; ++i) rig.poll();
    REQUIRE_FALSE(rig.driver->get_link_fault().empty());
    rig.mount.mute = false;
    rig.mount.ra_hours = 6.5;
    CHECK(rig.poll());
    CHECK(rig.driver->get_link_fault().empty());
    CHECK(rig.driver->get_right_ascension() == 6.5);
}

TEST_CASE("Bisque snapshot - the slew Tracking gate falls back to the frame when the live read fails",
          "[bisque][telescope][snapshot]") {
    Rig rig;
    REQUIRE(rig.poll());
    REQUIRE(rig.driver->get_tracking());
    rig.mount.fail_tracking_reads = 1;
    // The live IsTracking read errors; the frame says Tracking is on, as the Tracking getter does, so no refusal.
    CHECK_NOTHROW(rig.driver->slew_to_coordinates_async(12.0, 10.0));
    CHECK(rig.mount.fail_tracking_reads.load() == 0);
    CHECK(rig.mount.slew_commands.load() == 1);
}

// Falsified by: bisque_telescope_driver.cpp, the pulse-guide body: replace publish_measured_locked(token, measured)
// with drop_poll_in_flight_locked() after a successful pulse.
TEST_CASE("Bisque snapshot - the position after a pulse guide is measured at pulse end, not a poll later",
          "[bisque][telescope][snapshot]") {
    Rig rig;
    REQUIRE(rig.poll());
    REQUIRE(rig.driver->get_right_ascension() == 5.5);
    rig.mount.guide_ra_step_hours = 0.25;
    rig.driver->pulse_guide(2, 100);
    const auto deadline = std::chrono::steady_clock::now() + seconds(5);
    while (rig.driver->get_is_pulse_guiding() && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(milliseconds(5));
    }
    REQUIRE_FALSE(rig.driver->get_is_pulse_guiding());
    // No poll ran: the frame holds the position the pulse ended at.
    CHECK(rig.driver->get_right_ascension() == 5.75);
}

// Falsified by: bisque_telescope_driver.cpp, the pulse-guide body: call measure_frame() with mutex_ held, so the
// four sample exchanges block every getter.
TEST_CASE("Bisque snapshot - a getter is not blocked by the position measurement at pulse end",
          "[bisque][telescope][snapshot]") {
    Rig rig(kHeldReadTimeoutMs);
    REQUIRE(rig.poll());
    rig.mount.guide_ra_step_hours = 0.25;
    // The guide sends no GetRaDec: the first one held is the measurement's.
    PositionReadHold hold(rig.mount);
    rig.driver->pulse_guide(2, 100);
    REQUIRE(hold.latch.wait_entered());
    CHECK(rig.driver->get_is_pulse_guiding());
    CHECK_FALSE(hold.ended.load());
    (void)rig.driver->get_right_ascension();
    CHECK_FALSE(hold.ended.load());
    hold.latch.release();
    REQUIRE(alpacacore::test::wait_until([&] { return !rig.driver->get_is_pulse_guiding(); }));
    CHECK(rig.driver->get_right_ascension() == 5.75);
}

// Falsified by: bisque_telescope_driver.cpp, get_tracking_locked: remove the polled_.write on the success branch.
TEST_CASE("Bisque snapshot - the slew Tracking gate writes a successful live read through to the frame",
          "[bisque][telescope][snapshot]") {
    Rig rig;
    REQUIRE(rig.poll());
    REQUIRE(rig.driver->get_tracking());
    rig.mount.tracking = false;  // the poll has not run since
    try {
        rig.driver->slew_to_coordinates_async(12.0, 10.0);
        FAIL("a slew with Tracking off must be refused");
    } catch (const alpacacore::AlpacaException& e) {
        CHECK(e.error_code() == alpacacore::AlpacaError::InvalidOperation);
    }
    // The refused slew read Tracking live; the getter agrees without a poll.
    CHECK_FALSE(rig.driver->get_tracking());
}

// Falsified by: bisque_telescope_driver.cpp, own_slew_in_flight_locked: call publish_measurement_locked() instead of
// drop_poll_in_flight_locked() once IsSlewComplete answers true.
TEST_CASE("Bisque snapshot - a retarget after a finished slew makes no measurement exchanges in the initiator",
          "[bisque][telescope][snapshot]") {
    Rig rig;
    rig.mount.slew_polls_needed = 0;
    rig.driver->slew_to_coordinates_async(5.0, 10.0);
    rig.clock.advance(seconds(9));  // past the 8 s force window, no poll tick ran
    rig.mount.latency_ms = static_cast<int>(kLatency.count());
    const int reads_before = rig.mount.position_reads.load();
    const int transactions_before = rig.mount.transactions.load();
    rig.driver->slew_to_coordinates_async(6.0, 11.0);
    CHECK(rig.mount.position_reads.load() == reads_before);
    // IsSlewComplete, IsTracking and the slew command only.
    CHECK(rig.mount.transactions.load() - transactions_before <= 3);
    CHECK(rig.driver->get_slewing());
}

// Runs `body` on another thread and waits until the fake has started answering the exchange `started` counts, so the
// case times its getters while the driver is parked in TheSkyX.
template <typename Body>
std::thread run_while_parked(alpacacore::test::FakeBisqueMount& mount, Body body) {
    const int before = mount.transactions.load();
    std::thread worker(std::move(body));
    const auto deadline = std::chrono::steady_clock::now() + seconds(5);
    while (mount.transactions.load() < before + 1 && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(milliseconds(2));
    }
    return worker;
}

// A FindHome polls on the task clock, so a case that waits for it moves the clock on until it returns. The clock moves
// only while the home's thread sleeps on it, one poll per step, so a slow runner cannot push it past the 60 s deadline.
static void advance_until_done(Rig& rig, const std::atomic<bool>& done, std::thread::id home_thread) {
    const auto deadline = std::chrono::steady_clock::now() + seconds(10);
    while (!done.load() && std::chrono::steady_clock::now() < deadline) {
        if (rig.clock.wait_for_waiter_thread(home_thread, milliseconds(10))) {
            rig.clock.advance(seconds(1));
            static_cast<void>(rig.clock.wait_for_woken_settled(milliseconds(100)));
        }
    }
}

// Falsified by: bisque_telescope_driver.cpp, find_home: hold mutex_ across protocol.is_slew_complete().
TEST_CASE("Bisque snapshot - Name, Connected and RightAscension answer while FindHome runs in TheSkyX",
          "[bisque][telescope][snapshot]") {
    Rig rig(5000);
    REQUIRE(rig.poll());
    rig.mount.find_home_ms = 1500;
    rig.mount.slew_complete_ms = 1000;  // the home's first IsSlewComplete poll is slow
    const int queries_before = rig.mount.slew_complete_queries.load();
    std::atomic<bool> done{false};
    std::thread worker([&] {
        rig.driver->find_home();
        done = true;
    });
    const auto poll_deadline = std::chrono::steady_clock::now() + seconds(5);
    while (rig.mount.slew_complete_queries.load() == queries_before &&
           std::chrono::steady_clock::now() < poll_deadline) {
        std::this_thread::sleep_for(milliseconds(2));
    }
    const auto budget = milliseconds(500);
    CHECK(timed([&] { (void)rig.driver->get_name(); }) < budget);
    CHECK(timed([&] { (void)rig.driver->get_connected(); }) < budget);
    CHECK(timed([&] { (void)rig.driver->get_right_ascension(); }) < budget);
    rig.mount.find_home_ms = 0;  // TheSkyX arrives home: the next IsSlewComplete reports it
    rig.mount.slew_complete_ms = 0;
    advance_until_done(rig, done, worker.get_id());
    worker.join();
    // FindHome returned at once (#2809); its body sets AtHome once TheSkyX's home loop answers.
    const auto deadline = std::chrono::steady_clock::now() + seconds(10);
    while (!rig.driver->get_at_home() && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(milliseconds(5));
    }
    CHECK(rig.driver->get_at_home());
}

// Falsified by: bisque_protocol_wrapper.cpp, find_home: send the in-script loop
// "FindHome(); while(!IsSlewComplete) Sleep(1000);" with a 60 s timeout, as before #2494 (the fake holds the reply).
TEST_CASE("Bisque snapshot - a FindHome past the link-loss bound does not read as a lost link",
          "[bisque][snapshot][polled]") {
    Rig rig(5000);
    REQUIRE(rig.poll());
    rig.mount.find_home_ms = 1000000;  // homing until the case says so
    std::atomic<bool> done{false};
    auto worker = run_while_parked(rig.mount, [&] {
        try {
            rig.driver->find_home();
        } catch (const std::exception&) {  // a lost link fails the checks below
        }
        done = true;
    });
    // The task clock runs 31 s while TheSkyX homes; each tick still gets the wire between the home's short polls. A
    // FindHome that holds the wire never sleeps on the task clock, and no tick can run: the clock runs on alone.
    bool wire_held = false;
    for (int second = 0; second < 31; ++second) {
        const auto deadline = std::chrono::steady_clock::now() + seconds(5);
        while (!wire_held && rig.clock.waiter_count() == 0 && std::chrono::steady_clock::now() < deadline) {
            std::this_thread::sleep_for(milliseconds(1));
        }
        wire_held = wire_held || rig.clock.waiter_count() == 0;
        rig.clock.advance(seconds(1));
        if (!wire_held) REQUIRE(rig.poll());
    }
    CHECK_FALSE(wire_held);
    CHECK_NOTHROW((void)rig.driver->get_right_ascension());
    CHECK(rig.driver->get_connected());
    rig.mount.find_home_ms = 0;
    advance_until_done(rig, done, worker.get_id());
    worker.join();
    // FindHome returned at once (#2809); its body polls IsSlewComplete on the task clock until the home ends.
    for (int second = 0; second < 70 && !rig.driver->get_at_home(); ++second) {
        rig.clock.advance(seconds(1));
        REQUIRE(rig.clock.wait_for_woken_settled(seconds(5)));
    }
    CHECK(rig.driver->get_at_home());
}

// Falsified by: bisque_telescope_driver.cpp, kPulseGuideMaxMs: raise it to 30000 (and this case's pulse to 30000).
TEST_CASE("Bisque snapshot - the longest PulseGuide ends inside the link-loss bound", "[bisque][snapshot][polled]") {
    Rig rig(5000);
    REQUIRE(rig.poll());
    rig.mount.guide_ms = 1500;
    constexpr int kLongestPulseMs = 25000;
    const int before = rig.mount.guide_commands.load();
    rig.driver->pulse_guide(2, kLongestPulseMs);
    const auto deadline = std::chrono::steady_clock::now() + seconds(5);
    while (rig.mount.guide_commands.load() == before && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(milliseconds(2));
    }
    // No tick publishes while the guide holds the wire; the frame ages by the pulse and the response margin.
    rig.clock.advance(milliseconds(kLongestPulseMs + 1000));
    CHECK_NOTHROW((void)rig.driver->get_right_ascension());
    CHECK(rig.driver->get_connected());
}

// Falsified by: bisque_telescope_driver.cpp, sync_to_coordinates: call publish_measurement_locked() with mutex_ held.
TEST_CASE("Bisque snapshot - RightAscension answers while the read at the end of SyncToCoordinates is slow",
          "[bisque][telescope][snapshot]") {
    Rig rig(5000);
    REQUIRE(rig.poll());
    rig.mount.position_ms = 1000;
    std::thread worker([&] { rig.driver->sync_to_coordinates(5.75, 18.0); });  // within the 5 deg bound (#2410)
    // The Sync exchange is fast; the position read that follows is the slow one.
    const auto deadline = std::chrono::steady_clock::now() + seconds(5);
    while (rig.mount.ra_hours.load() != 5.75 && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(milliseconds(2));
    }
    std::this_thread::sleep_for(milliseconds(100));
    CHECK(timed([&] { (void)rig.driver->get_right_ascension(); }) < milliseconds(500));
    worker.join();
    CHECK(rig.driver->get_right_ascension() == 5.75);
}

// Falsified by: bisque_telescope_driver.cpp, set_tracking: hold mutex_ across protocol.set_tracking().
TEST_CASE("Bisque snapshot - Name, Connected and Tracking answer while a SetTracking exchange is slow",
          "[bisque][telescope][snapshot]") {
    Rig rig(5000);
    REQUIRE(rig.poll());
    rig.mount.set_tracking_ms = 1000;
    auto worker = run_while_parked(rig.mount, [&] { rig.driver->set_tracking(false); });
    CHECK(timed([&] { (void)rig.driver->get_name(); }) < milliseconds(500));
    CHECK(timed([&] { (void)rig.driver->get_connected(); }) < milliseconds(500));
    CHECK(timed([&] { (void)rig.driver->get_tracking(); }) < milliseconds(500));
    worker.join();
}

namespace {

// Starts `initiator` on a thread, waits until its TheSkyX command (the `exchanges`-th transaction after the call) is
// on the wire, calls AbortSlew, then checks that Slewing ends: the abort reached TheSkyX after the command, so the
// mount is stopped and the driver must say so. The fake counts a transaction when the command arrives, before its
// 300 ms latency, so the abort starts while the initiator is still inside that exchange.
void abort_during_initiator_exchange(int exchanges,
                                     const std::function<void(alpacacore::TelescopeDriver&)>& initiator) {
    Rig rig(5000);
    REQUIRE(rig.poll());
    rig.mount.latency_ms = 300;
    rig.mount.slew_polls_needed = 100000;
    const int before = rig.mount.transactions.load();
    std::thread worker([&] { initiator(*rig.driver); });
    const auto deadline = std::chrono::steady_clock::now() + seconds(5);
    while (rig.mount.transactions.load() < before + exchanges && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(milliseconds(2));
    }
    REQUIRE(rig.mount.transactions.load() >= before + exchanges);
    rig.driver->abort_slew();
    worker.join();
    rig.mount.latency_ms = 0;
    CHECK(alpacacore::test::slewing_ends_verified(*rig.driver, rig.clock));
}

}  // namespace

// Falsified by: bisque_telescope_driver.cpp, move_axis: drop initiator_mutex_ so the start exchange runs outside it.
TEST_CASE("Bisque snapshot - AbortSlew during the MoveAxis start exchange leaves Slewing false",
          "[bisque][telescope][snapshot]") {
    abort_during_initiator_exchange(1, [](alpacacore::TelescopeDriver& d) { d.move_axis(0, 128 * 15.0411 / 3600.0); });
}

// Falsified by: bisque_telescope_driver.cpp, slew_to_coordinates_async: drop initiator_mutex_ so the slew command
// and note_slew_started_locked() run outside it.
TEST_CASE("Bisque snapshot - AbortSlew during the SlewToCoordinatesAsync exchange leaves Slewing false",
          "[bisque][telescope][snapshot]") {
    abort_during_initiator_exchange(2, [](alpacacore::TelescopeDriver& d) { d.slew_to_coordinates_async(5.0, 10.0); });
}

// Falsified by: bisque_telescope_driver.cpp, wait_for_slew_complete: clear slewing_cached_ without the
// check_waiting_slew() before it.
TEST_CASE("Bisque snapshot - a SlewToCoordinates that completes does not clear the Slewing of a retarget",
          "[bisque][telescope][snapshot]") {
    Rig rig;
    rig.mount.slew_polls_needed = 0;  // the first IsSlewComplete of the sync slew answers complete
    bool retargeted = false;
    // The seam runs on the slewing thread after the completion answer and the position read, before the wait applies
    // Slewing false: the window a second client's retarget can land in.
    bq::seams_for_testing(*rig.driver).slew_complete.set([&] {
        if (retargeted) return;
        retargeted = true;
        rig.mount.slew_polls_needed = 100000;
        rig.driver->slew_to_coordinates_async(6.0, 11.0);
    });
    std::atomic<bool> done{false};
    std::atomic<int> code{0};
    std::thread worker([&] {
        code = alpacacore::test::error_code_of([&] { rig.driver->slew_to_coordinates(5.0, 10.0); });
        done = true;
    });
    step_clock_until(rig.clock, done);  // the landing gate's 500 ms sleep (#2410)
    worker.join();
    CHECK(code.load() == alpacacore::AlpacaError::InvalidOperation);  // #3921: the retarget took it over
    bq::seams_for_testing(*rig.driver).slew_complete.set({});
    REQUIRE(retargeted);
    REQUIRE(rig.mount.slew_commands.load() == 2);
    REQUIRE(rig.mount.slewing.load());
    // The completion was about the first slew; the retarget is still in flight.
    CHECK(rig.driver->get_slewing());
}

// Falsified by: bisque_telescope_driver.cpp, set_connected: move lock.unlock() below the seed sample_frame(), so
// mutex_ is held across the handshake, IsParked and the seed.
TEST_CASE("Bisque snapshot - Name and Connected answer while the connect waits on IsParked",
          "[bisque][telescope][snapshot]") {
    Rig rig(5000);
    rig.driver->set_connected(false);
    rig.mount.is_parked_ms = 1500;
    const int before = rig.mount.transactions.load();
    std::thread worker([&] { rig.driver->set_connected(true); });
    // The handshake is one transaction; the next one is the IsParked query the fake holds.
    const auto deadline = std::chrono::steady_clock::now() + seconds(5);
    while (rig.mount.transactions.load() < before + 2 && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(milliseconds(2));
    }
    REQUIRE(rig.mount.transactions.load() >= before + 2);
    CHECK(timed([&] { (void)rig.driver->get_name(); }) < milliseconds(500));
    CHECK(timed([&] { (void)rig.driver->get_connected(); }) < milliseconds(500));
    worker.join();
    CHECK(rig.driver->get_connected());
}

// Falsified by: bisque_telescope_driver.cpp, park: hold mutex_ across protocol.is_parked() in the poll loop.
TEST_CASE("Bisque snapshot - Connected and AtPark answer while a Park polls IsParked",
          "[bisque][telescope][snapshot]") {
    Rig rig(5000);
    REQUIRE(rig.poll());
    rig.mount.is_parked_ms = 1500;
    const int before = rig.mount.transactions.load();
    std::thread worker([&] { rig.driver->park(); });
    // The park command is one transaction; the next one is the first IsParked poll the fake holds.
    const auto deadline = std::chrono::steady_clock::now() + seconds(5);
    while (rig.mount.transactions.load() < before + 2 && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(milliseconds(2));
    }
    REQUIRE(rig.mount.transactions.load() >= before + 2);
    CHECK(timed([&] { (void)rig.driver->get_connected(); }) < milliseconds(500));
    CHECK(timed([&] { (void)rig.driver->get_at_park(); }) < milliseconds(500));
    worker.join();
    // Park returned at once (#2809); its body sets AtPark once the held IsParked poll answers.
    const auto parked_by = std::chrono::steady_clock::now() + seconds(10);
    while (!rig.driver->get_at_park() && std::chrono::steady_clock::now() < parked_by) {
        std::this_thread::sleep_for(milliseconds(5));
    }
    CHECK(rig.driver->get_at_park());
}

// Falsified by: bisque_telescope_driver.cpp, set_connected(false): call protocol.disconnect() before lock.unlock(), so
// mutex_ is held while the close waits for the guide reply on the wrapper's lock.
TEST_CASE("Bisque snapshot - Connected answers while a disconnect waits for a PulseGuide reply",
          "[bisque][telescope][snapshot]") {
    Rig rig(5000);
    REQUIRE(rig.poll());
    rig.mount.latency_ms = 1500;
    const int before = rig.mount.transactions.load();
    rig.driver->pulse_guide(2, 100);
    const auto on_wire = std::chrono::steady_clock::now() + seconds(5);
    while (rig.mount.transactions.load() < before + 1 && std::chrono::steady_clock::now() < on_wire) {
        std::this_thread::sleep_for(milliseconds(2));
    }
    REQUIRE(rig.mount.transactions.load() >= before + 1);
    std::thread worker([&] { rig.driver->set_connected(false); });
    // Connected reads true until the disconnect clears the state, then false; no read waits for the guide reply.
    bool connected = true;
    auto slowest = std::chrono::microseconds(0);
    const auto deadline = std::chrono::steady_clock::now() + seconds(5);
    while (connected && std::chrono::steady_clock::now() < deadline) {
        slowest = std::max(slowest, timed([&] { connected = rig.driver->get_connected(); }));
    }
    worker.join();
    CHECK_FALSE(connected);
    CHECK(slowest < milliseconds(500));
}

// Falsified by: bisque_telescope_driver.cpp, wait_for_slew_complete: hold mutex_ across
// BisqueProtocolWrapper::instance().is_slew_complete().
TEST_CASE("Bisque snapshot - RightAscension, Slewing and Connected answer while SlewToCoordinates polls IsSlewComplete",
          "[bisque][telescope][snapshot]") {
    Rig rig(5000);
    REQUIRE(rig.poll());
    rig.mount.slew_polls_needed = 0;  // the first poll answers complete; only the landing gate sleeps (#2410)
    rig.mount.slew_complete_ms = 1500;
    rig.mount.land_on_target = true;
    const int before = rig.mount.transactions.load();
    std::atomic<bool> done{false};
    std::atomic<bool> threw{false};
    std::thread worker([&] {
        try {
            rig.driver->slew_to_coordinates(5.0, 10.0);
        } catch (...) {
            threw = true;
        }
        done = true;
    });
    // IsTracking and the slew command come first; the third transaction is the IsSlewComplete poll the fake holds.
    const auto deadline = std::chrono::steady_clock::now() + seconds(5);
    while (rig.mount.transactions.load() < before + 3 && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(milliseconds(2));
    }
    REQUIRE(rig.mount.transactions.load() >= before + 3);
    CHECK(timed([&] { (void)rig.driver->get_right_ascension(); }) < milliseconds(500));
    CHECK(timed([&] { (void)rig.driver->get_slewing(); }) < milliseconds(500));
    CHECK(timed([&] { (void)rig.driver->get_connected(); }) < milliseconds(500));
    step_clock_until(rig.clock, done);
    worker.join();
    CHECK_FALSE(threw.load());
    CHECK_FALSE(rig.driver->get_slewing());
}

namespace {

// Starts `initiator` on a thread with every TheSkyX reply held 1 s, waits until its `exchanges`-th transaction is on
// the wire, and times Connected and Slewing against it.
void getters_answer_during_exchange(int exchanges, const std::function<void(alpacacore::TelescopeDriver&)>& initiator) {
    Rig rig(5000);
    REQUIRE(rig.poll());
    rig.mount.latency_ms = 1000;
    rig.mount.slew_polls_needed = 100000;
    const int before = rig.mount.transactions.load();
    std::thread worker([&] { initiator(*rig.driver); });
    const auto deadline = std::chrono::steady_clock::now() + seconds(5);
    while (rig.mount.transactions.load() < before + exchanges && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(milliseconds(2));
    }
    REQUIRE(rig.mount.transactions.load() >= before + exchanges);
    CHECK(timed([&] { (void)rig.driver->get_connected(); }) < milliseconds(500));
    CHECK(timed([&] { (void)rig.driver->get_slewing(); }) < milliseconds(500));
    worker.join();
}

}  // namespace

// Falsified by: bisque_telescope_driver.cpp, move_axis: hold mutex_ across protocol.start_open_loop_motion().
TEST_CASE("Bisque snapshot - Connected and Slewing answer while the MoveAxis start exchange is slow",
          "[bisque][telescope][snapshot]") {
    getters_answer_during_exchange(1, [](alpacacore::TelescopeDriver& d) { d.move_axis(0, 128 * 15.0411 / 3600.0); });
}

// Falsified by: bisque_telescope_driver.cpp, slew_to_coordinates_async: hold mutex_ across protocol.slew_to_ra_dec().
TEST_CASE("Bisque snapshot - Connected and Slewing answer while the SlewToCoordinatesAsync command is slow",
          "[bisque][telescope][snapshot]") {
    getters_answer_during_exchange(2, [](alpacacore::TelescopeDriver& d) { d.slew_to_coordinates_async(5.0, 10.0); });
}

// Falsified by: bisque_telescope_driver.cpp, unpark: hold mutex_ across protocol.unpark().
TEST_CASE("Bisque snapshot - Connected and Slewing answer while the Unpark command is slow",
          "[bisque][telescope][snapshot]") {
    getters_answer_during_exchange(1, [](alpacacore::TelescopeDriver& d) { d.unpark(); });
}

// Falsified by: bisque_telescope_driver.cpp, set_park: hold mutex_ across protocol.set_park_position().
TEST_CASE("Bisque snapshot - Connected and Slewing answer while the SetPark command is slow",
          "[bisque][telescope][snapshot]") {
    getters_answer_during_exchange(1, [](alpacacore::TelescopeDriver& d) { d.set_park(); });
}

namespace {

// Holds the position read of one status tick in the fake, lets `write` land while it is held, then releases it. The
// tick's token was taken before the read, so `write` (a state change made under mutex_ before it reaches the wire)
// is newer than it. `landed` says when the write has taken effect.
void tick_overtaken_by_write(Rig& rig, const std::function<void()>& write, const std::function<bool()>& landed) {
    std::atomic<bool> in_read{false};
    std::atomic<bool> release{false};
    rig.mount.on_position_read = [&] {
        in_read = true;
        while (!release.load()) std::this_thread::sleep_for(milliseconds(1));
    };
    auto tick = std::async(std::launch::async, [&] { return rig.poll(); });
    const auto deadline = std::chrono::steady_clock::now() + seconds(5);
    while (!in_read.load() && std::chrono::steady_clock::now() < deadline) std::this_thread::sleep_for(milliseconds(1));
    REQUIRE(in_read.load());
    std::thread writer(write);
    while (!landed() && std::chrono::steady_clock::now() < deadline) std::this_thread::sleep_for(milliseconds(1));
    release = true;
    CHECK(tick.get());
    writer.join();
    rig.mount.on_position_read = nullptr;
}

}  // namespace

// Falsified by: bisque_telescope_driver.cpp, probe(): take the token with polled_.begin_poll() after the position
// read instead of before the completion read (the write is then older than the token and the frame publishes).
TEST_CASE("Bisque snapshot - a write between the tick's token and its publish drops the frame and the slew outcome",
          "[bisque][telescope][snapshot][polled]") {
    Rig rig(5000);
    REQUIRE(rig.poll());
    rig.mount.land_on_target = true;
    rig.mount.slew_polls_needed = 0;
    rig.driver->slew_to_coordinates_async(5.0, 10.0);
    rig.clock.advance(seconds(9));  // past the 8 s force window: the tick asks IsSlewComplete
    REQUIRE(rig.driver->get_slewing());

    // AbortSlew ends the slew and drops the tick in flight under mutex_ before its command waits for the wire.
    std::atomic<bool> stopping{false};
    bq::seams_for_testing(*rig.driver).stopping.set([&] { stopping = true; });
    tick_overtaken_by_write(rig, [&] { rig.driver->abort_slew(); }, [&] { return stopping.load(); });
    bq::seams_for_testing(*rig.driver).stopping.set(nullptr);

    // The tick measured the landed position and the completed slew, and neither is visible: the frame was dropped.
    CHECK(rig.driver->get_right_ascension() == 5.5);
    CHECK(rig.driver->get_declination() == 20.0);

    REQUIRE(rig.poll());  // the next tick publishes
    CHECK(rig.driver->get_right_ascension() == 5.0);
    CHECK(rig.driver->get_declination() == 10.0);
}

// Falsified by: bisque_telescope_driver.cpp, probe(): drop the `slewing_cached_ = false` on a completed slew.
TEST_CASE("Bisque snapshot - a tick's slew outcome and its frame arrive together",
          "[bisque][telescope][snapshot][polled]") {
    Rig rig(5000);
    REQUIRE(rig.poll());
    rig.mount.land_on_target = true;
    rig.mount.slew_polls_needed = 0;
    rig.driver->slew_to_coordinates_async(5.0, 10.0);
    rig.clock.advance(seconds(9));
    REQUIRE(rig.poll());  // IsSlewComplete reads true: the landing gate takes its first read
    rig.clock.advance(seconds(1));
    REQUIRE(rig.poll());  // the second read agrees: the mount is still, and Slewing clears with that frame
    CHECK_FALSE(rig.driver->get_slewing());
    CHECK(rig.driver->get_right_ascension() == 5.0);

    // A failed completion read is kept with its frame too: Slewing stays true and says why until a reply clears it.
    rig.mount.land_on_target = false;
    rig.mount.slew_polls_needed = 100000;
    rig.mount.fail_slew_polls = 1;
    rig.driver->slew_to_coordinates_async(6.0, 11.0);
    rig.clock.advance(seconds(9));
    REQUIRE(rig.poll());
    alpacacore::test::require_alpaca_error([&] { (void)rig.driver->get_slewing(); },
                                           alpacacore::AlpacaError::DriverException);
    REQUIRE(rig.poll());
    CHECK(rig.driver->get_slewing());
}

// Falsified by: bisque_telescope_driver.cpp, probe(): hold mutex_ from the token to the publish, across the exchanges.
TEST_CASE("Bisque snapshot - getters answer from the frame while a tick holds its position read on the wire",
          "[bisque][telescope][snapshot][polled]") {
    Rig rig(kHeldReadTimeoutMs);
    REQUIRE(rig.poll());
    PositionReadHold hold(rig.mount);
    auto tick = std::async(std::launch::async, [&] { return rig.poll(); });
    REQUIRE(hold.latch.wait_entered());  // the tick is on the wire
    const std::pair<const char*, std::function<void()>> reads[] = {
        {"RightAscension", [&] { (void)rig.driver->get_right_ascension(); }},
        {"Declination", [&] { (void)rig.driver->get_declination(); }},
        {"Tracking", [&] { (void)rig.driver->get_tracking(); }},
        {"Slewing", [&] { (void)rig.driver->get_slewing(); }},
        {"Connected", [&] { (void)rig.driver->get_connected(); }},
        {"DeviceState", [&] { (void)rig.driver->get_device_state(); }},
    };
    for (const auto& [name, read] : reads) {
        CAPTURE(name);
        read();
        CHECK_FALSE(hold.ended.load());
    }
    hold.latch.release();
    CHECK(tick.get());
}
