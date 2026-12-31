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

// SynScan getters and DeviceState served from the polled snapshot (decision 0010, SynScan adoption; link-loss
// policy of decision 0009; issue #1247). The driver runs on a FakeTaskClock, so its status poll runs only when a
// case advances the clock, and the fake handset answers on the wall clock after an injected latency per
// transaction: a getter that asked the handset would pay it and show in the transaction count.

#include <alpacacore/telescope_driver.h>
#include <alpacacore/util/client_utc_warning.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/host_clock_trust.h>
#include <alpacacore/util/link_health.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/util/serial_io.h>
#include <alpacacore/vendor/synscan/synscan_protocol_wrapper.h>
#include <alpacacore/vendor/synscan/synscan_telescope_driver.h>
#include <sys/resource.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <functional>
#include <future>
#include <initializer_list>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>
#include <thread>
#include <utility>
#include <variant>
#include <vector>

#include "catch2_compat.h"
#include "concurrency_stress.h"
#include "driver_rig.h"
#include "fake_mount_server.h"
#include "fake_synscan_handset.h"
#include "fake_task_clock.h"
#include "lost_mount_entry_cases.h"
#include "pty_responder.h"

namespace {

namespace sc = alpacacore::vendor::synscan;
using alpacacore::test::FakeTaskClock;
using std::chrono::milliseconds;
using std::chrono::seconds;

constexpr auto kLatency = milliseconds(100);
// A getter that reached the handset would pay kLatency, so the budget only has to sit below it. Sanitized builds
// run several times slower on a loaded runner and get more room; the transaction count is the strict check.
#if defined(__SANITIZE_ADDRESS__) || defined(__SANITIZE_THREAD__)
#define ALPACACORE_TESTS_SANITIZED 1
#elif defined(__has_feature)
#if __has_feature(address_sanitizer) || __has_feature(thread_sanitizer) || __has_feature(undefined_behavior_sanitizer)
#define ALPACACORE_TESTS_SANITIZED 1
#endif
#endif
#if defined(ALPACACORE_TESTS_SANITIZED)
constexpr auto kGetterBudget = milliseconds(60);
#else
constexpr auto kGetterBudget = milliseconds(20);
#endif

struct Handset {
    std::atomic<int> transactions{0};
    std::function<void()> on_third_request;  // installed before starting Connect
    std::atomic<int> latency_ms{0};
    std::atomic<bool> mute{false};
    std::atomic<bool> garbage{false};  // every command but the echo and `V` gets an unparseable "?#" at once
    std::atomic<bool> slewing{false};
    std::atomic<int> tracking_mode{1};
    std::atomic<char> pier{'E'};       // 0 = the handset does not answer 'p'
    std::atomic<int> w_latency_ms{0};  // a handset slow on `w` (site) only, answering it unparseably
    std::atomic<bool> w_entered{false};
    std::atomic<bool> w_silent{false};  // the handset ignores `w` (site) entirely
    std::atomic<int> w_count{0};
    std::atomic<FakeTaskClock*> w_advances{nullptr};  // `w` moves this clock 3 s on, as a slow site read does
    std::atomic<bool> w_site{false};  // `w` answers a site (33d51'24" S, 151d12'54" E) instead of an unparseable '#'
    std::atomic<uint32_t> ra_counts{0x5CECE2};  // the position `e` answers (24-bit); a GOTO (`r`) lands on its aim
    std::atomic<uint32_t> dec_counts{0xD001B9};
    // #2412: non-zero, each `e` moves RA on by this many counts first: a mount that keeps moving through any stop.
    std::atomic<uint32_t> ra_drift{0};
    std::atomic<int> m_count{0};  // cancels ('M') received
    std::atomic<int> l_count{0};  // GOTO status reads ('L') received
    std::mutex site_mutex;
    std::string written_site;  // the eight site bytes of the last `W`, which a plain `w` answers
};

std::string position_reply(const Handset& st) {
    char out[32];
    std::snprintf(out, sizeof(out), "%06X00,%06X00#", st.ra_counts.load() & 0xFFFFFFu,
                  st.dec_counts.load() & 0xFFFFFFu);
    return out;
}

std::string reply(Handset& st, const std::string& chunk) {
    if (st.transactions.fetch_add(1) == 2 && st.on_third_request) st.on_third_request();
    if (chunk.empty()) return "0#";
    if (st.mute.load() && chunk[0] != 'K' && chunk[0] != 'V') return "";
    if (st.garbage.load() && chunk[0] != 'K' && chunk[0] != 'V') return "?#";
    if (st.latency_ms.load() > 0) std::this_thread::sleep_for(milliseconds(st.latency_ms.load()));
    switch (chunk[0]) {
        case 'K':
            return std::string(1, chunk.size() > 1 ? chunk[1] : 'K') + "#";
        case 'V':
            return "042A00#";
        case 'e':
            st.ra_counts.fetch_add(st.ra_drift.load());
            return position_reply(st);
        case 'r':  // "r" + 6 hex + "00" + "," + 6 hex + "00": the handset lands exactly on the aim
            if (chunk.size() < 18) return "";
            st.ra_counts.store(static_cast<uint32_t>(std::strtoul(chunk.substr(1, 6).c_str(), nullptr, 16)));
            st.dec_counts.store(static_cast<uint32_t>(std::strtoul(chunk.substr(10, 6).c_str(), nullptr, 16)));
            return "#";
        case 'z':
            return "8A4FDA00,0D527400#";
        case 'L':
            st.l_count.fetch_add(1);
            return st.slewing.load() ? "1#" : "0#";
        case 'M':  // the cancel ends a GOTO: AbortSlew verifies the mount stopped (#2412)
            st.m_count.fetch_add(1);
            st.slewing.store(false);
            return "#";
        case 'm':  // mount model: an EQ mount
            return std::string(1, '\x32') + "#";
        case 'h':
            return alpacacore::test::synscan_time_reply();
        case 'p':
            return st.pier.load() == 0 ? std::string("#") : std::string(1, st.pier.load()) + "#";
        case 't':
            return std::string(1, static_cast<char>(st.tracking_mode.load())) + "#";
        case 'T':
            if (chunk.size() > 1) st.tracking_mode.store(chunk[1]);
            return "#";
        case 'w':
            st.w_count.fetch_add(1);
            if (FakeTaskClock* c = st.w_advances.load()) c->advance(std::chrono::seconds(3));
            if (st.w_silent.load()) {
                st.w_entered.store(true);
                return "";
            }
            if (st.w_site.load()) return std::string("\x21\x33\x18\x01\x97\x0c\x36\x00#", 9);
            if (st.w_latency_ms.load() > 0) {
                st.w_entered.store(true);
                std::this_thread::sleep_for(milliseconds(st.w_latency_ms.load()));
                return "#";
            }
            {
                // A handset reads back the site it was given; with none written, `w` is unparseable.
                const std::lock_guard<std::mutex> lock(st.site_mutex);
                if (!st.written_site.empty()) return st.written_site + "#";
            }
            return "#";
        case 'W':
            if (chunk.size() == 9) {
                const std::lock_guard<std::mutex> lock(st.site_mutex);
                st.written_site = chunk.substr(1);
            }
            return "#";
        default:
            return "#";
    }
}

// The poll period and the real time a tick may take to settle. The poll waits its first period on the fake clock, so
// a driver whose clock is not advanced makes no tick of its own: one tick is one advance.
constexpr auto kPollPeriod = seconds(1);
constexpr auto kSettle = milliseconds(3000);

// The serial cases' response timeout. Long enough that a read which waited it out could not pass for a hangup (each
// such case checks the call returned in under half of it).
constexpr int kLinkReadTimeoutMs = 1000;

// Every case runs on a PolledRig (driver_rig.h): the rig owns the fake clock, the fake handset and the driver, builds
// the driver without connecting it, and its pause() and poll_now() are the driver's status-poll seams (SynScanRig
// below). The after-sample, wire-turn and closing hooks are called on rig.driver() directly: they are SynScan-only
// seams of synscan_telescope_driver.cpp, not util::PolledState features, so the shared rig has no member for them. A
// TCP case names the rig's handset state `st` and its driver `driver`, the names its assertions use.

// The rig both transports share: the poll timing and the driver's two status-poll seams.
template <typename Fake>
struct SynScanRig : alpacacore::test::PolledRig<Fake, alpacacore::TelescopeDriver> {
    using Base = alpacacore::test::PolledRig<Fake, alpacacore::TelescopeDriver>;
    SynScanRig(typename Base::Factory make, int response_timeout_ms)
        : Base({kPollPeriod, kSettle}, std::move(make), sc::set_status_poll_paused_for_testing,
               sc::poll_status_now_for_testing),
          timeout_ms(response_timeout_ms) {}
    const int timeout_ms;  // the response timeout the driver was built with
};

// A handset behind a loopback TCP server (SynScan Wi-Fi).
struct TcpHandset {
    std::shared_ptr<Handset> st = std::make_shared<Handset>();
    alpacacore::test::FakeMountServer server{[state = st](const std::string& c) { return reply(*state, c); }};
};

// A driver on the handset's server, not yet connected. Without a site, the driver has no site to compute from but the
// handset's `w`.
std::unique_ptr<alpacacore::TelescopeDriver> make_tcp_driver(TcpHandset& fake, FakeTaskClock& clock,
                                                             int response_timeout_ms, bool with_site,
                                                             int device_number = 0) {
    sc::ConnectionInfo info;
    info.type = sc::ConnectionType::Network;
    info.host = "127.0.0.1";
    info.tcp_port = fake.server.port();
    info.response_timeout_ms = response_timeout_ms;
    if (!with_site) {
        return sc::create_synscan_telescope_with_site(device_number, info, sc::SynScanVersion::V4, std::nullopt,
                                                      std::nullopt, std::nullopt, false,
                                                      sc::SynScanAlignmentSetting::Auto, clock);
    }
    return sc::create_synscan_telescope_with_site(device_number, info, sc::SynScanVersion::V4, -33.856784, 151.215297,
                                                  42.0, false, sc::SynScanAlignmentSetting::Auto, clock);
}

// The default 300 ms response timeout is short, so a muted handset fails fast; a case that injects a latency passes a
// timeout above it, so a slow reply is an answer.
struct TcpRig : SynScanRig<TcpHandset> {
    explicit TcpRig(int response_timeout_ms = 300, bool with_site = true)
        : SynScanRig(
              [response_timeout_ms, with_site](TcpHandset& fake, FakeTaskClock& clock) {
                  return make_tcp_driver(fake, clock, response_timeout_ms, with_site);
              },
              response_timeout_ms) {}
};

// A handset on a pty behind a by-id style link (ReplugPort), so a case can pull the cable and plug a new handset in
// under the same name.
struct SerialHandset {
    std::shared_ptr<Handset> st = std::make_shared<Handset>();
    std::unique_ptr<alpacacore::test::PtyResponder> handset = plug();
    alpacacore::test::ReplugPort port{*handset};

    std::unique_ptr<alpacacore::test::PtyResponder> plug() const {
        const auto state = st;
        return std::make_unique<alpacacore::test::PtyResponder>(
            [state](const std::string& c) { return reply(*state, c); }, "SynScan handset");
    }
    // A new handset on a new pty, under the configured name.
    void replug() {
        handset = plug();
        port.replug(*handset);
    }
};

// The driver on the handset's by-id link with the configured site, not yet connected.
struct SerialRig : SynScanRig<SerialHandset> {
    explicit SerialRig(bool sync_time = false, int response_timeout_ms = kLinkReadTimeoutMs)
        : SynScanRig(
              [sync_time, response_timeout_ms](SerialHandset& fake, FakeTaskClock& clock) {
                  sc::ConnectionInfo info;
                  info.type = sc::ConnectionType::Serial;
                  info.port_path = fake.port.path.string();
                  info.response_timeout_ms = response_timeout_ms;
                  return sc::create_synscan_telescope_with_site(0, info, sc::SynScanVersion::V4, -33.856784, 151.215297,
                                                                42.0, sync_time, sc::SynScanAlignmentSetting::Auto,
                                                                clock);
              },
              response_timeout_ms) {}
};

// The wrapper is a process-wide singleton, and ~PolledRig disconnects only a driver that still reads Connected: a
// serial case declares this right after its rig, so the driver is disconnected first whatever it reads, and the port
// is released for the next case. It swallows a throw as ~PolledRig does: it runs while a failed REQUIRE unwinds, and a
// throw then would reach std::terminate.
struct ReleasePort {
    alpacacore::TelescopeDriver& driver;
    ~ReleasePort() {
        try {
            driver.set_connected(false);
        } catch (...) {  // a destructor must not throw
        }
    }
};

// Connects and parks the poll body on the clock, so only the case's own calls reach the handset.
void connect_serial(SerialRig& rig) {
    rig.driver().set_connected(true);
    REQUIRE(rig.driver().get_connected());
    rig.pause(true);
    REQUIRE(rig.clock().wait_for_waiters(1, kSettle));
}

// Moves the task clock and waits until every woken body has parked on it again or ended. Not rig.tick(): that also
// requires a parked waiter afterwards, and a case whose poll or body ends leaves none.
void advance_settled(SerialRig& rig, std::chrono::milliseconds by) {
    rig.clock().advance(by);
    REQUIRE(rig.clock().wait_for_woken_settled(kSettle));
}

bool has_entry(const alpacacore::TelescopeDriver& driver, const std::string& name) {
    for (const auto& entry : driver.get_device_state()) {
        if (entry.name == name) return true;
    }
    return false;
}

using alpacacore::test::parse_timestamp;
using alpacacore::test::require_alpaca_error;
using alpacacore::test::time_stamp_of;
using alpacacore::test::timed;

}  // namespace

TEST_CASE("SynScan snapshot - getters and DeviceState make no handset transaction at 100 ms per transaction",
          "[synscan][telescope][snapshot]") {
    TcpRig rig;
    const auto& st = rig.fake().st;
    auto* const driver = &rig.driver();
    REQUIRE(rig.fake().server.ok());
    REQUIRE(rig.connect());  // the poll is parked: the connect's reads are over
    REQUIRE(driver->get_connected());
    driver->set_utc_date(std::chrono::system_clock::time_point{seconds(1800000000)});

    st->latency_ms = static_cast<int>(kLatency.count());
    const int before = st->transactions.load();

    const std::vector<std::pair<const char*, std::function<void()>>> reads = {
        {"RightAscension", [&] { (void)driver->get_right_ascension(); }},
        {"Declination", [&] { (void)driver->get_declination(); }},
        {"Azimuth", [&] { (void)driver->get_azimuth(); }},
        {"Altitude", [&] { (void)driver->get_altitude(); }},
        {"Slewing", [&] { (void)driver->get_slewing(); }},
        {"Tracking", [&] { (void)driver->get_tracking(); }},
        {"SideOfPier", [&] { (void)driver->get_side_of_pier(); }},
        {"UTCDate", [&] { (void)driver->get_utc_date(); }},
        {"SiderealTime", [&] { (void)driver->get_sidereal_time(); }},
        {"AtPark", [&] { (void)driver->get_at_park(); }},
        {"AtHome", [&] { (void)driver->get_at_home(); }},
        {"IsPulseGuiding", [&] { (void)driver->get_is_pulse_guiding(); }},
        {"TrackingRate", [&] { (void)driver->get_tracking_rate(); }},
        {"DeviceState", [&] { (void)driver->get_device_state(); }},
    };
    for (const auto& [name, read] : reads) {
        CAPTURE(name);
        CHECK(alpacacore::test::returns_within(kGetterBudget, read));
    }
    CHECK(st->transactions.load() == before);
    // DeviceState drops a getter that throws, so a read that quietly failed would still be fast: name what must be in
    // it.
    for (const char* name : {"RightAscension", "Declination", "Slewing", "Tracking", "TimeStamp"}) {
        CAPTURE(name);
        CHECK(has_entry(*driver, name));
    }
    driver->set_connected(false);
}

TEST_CASE("SynScan snapshot - a setter's value is read back at once and a stale poll does not undo it",
          "[synscan][telescope][snapshot]") {
    TcpRig rig;
    auto* const driver = &rig.driver();
    REQUIRE(rig.fake().server.ok());
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    REQUIRE(driver->get_tracking());

    driver->set_tracking(false);
    CHECK_FALSE(driver->get_tracking());  // read-after-write, with no poll between

    // A poll that sampled before a write publishes after it: the write wins.
    driver->set_tracking(true);
    rig.pause(true);
    std::atomic<bool> once{false};
    sc::set_status_poll_after_sample_hook_for_testing(rig.driver(), [&] {
        if (!once.exchange(true)) driver->set_tracking(false);
    });
    rig.poll_now();  // samples tracking on, then the hook writes off
    CHECK_FALSE(driver->get_tracking());
    sc::set_status_poll_after_sample_hook_for_testing(rig.driver(), nullptr);
    rig.poll_now();  // the next poll reads the handset, which holds off
    CHECK_FALSE(driver->get_tracking());
    driver->set_connected(false);
}

TEST_CASE("SynScan snapshot - a sync, a slew start and a clock write are read back at once",
          "[synscan][telescope][snapshot]") {
    TcpRig rig;
    const auto& st = rig.fake().st;
    auto* const driver = &rig.driver();
    REQUIRE(rig.fake().server.ok());
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    rig.pause(true);

    // The fake handset keeps answering 08h42m RA / -67 deg Dec. The pulse-guide position override holds the synced
    // value for 10 s of task clock; past it the frame is what answers, so it must carry the synced position too.
    // Each Sync stays within 5 deg of where the mount reads (the Sync bound, #2412).
    const auto past_override = seconds(11);
    driver->sync_to_coordinates(8.8, -66.0);
    rig.clock().advance(past_override);
    CHECK(std::abs(driver->get_right_ascension() - 8.8) < 1e-9);
    CHECK(std::abs(driver->get_declination() - (-66.0)) < 1e-9);

    // A poll that sampled before the sync publishes after it: the sync wins.
    std::atomic<bool> once{false};
    sc::set_status_poll_after_sample_hook_for_testing(rig.driver(), [&] {
        if (!once.exchange(true)) driver->sync_to_coordinates(9.0, -64.0);
    });
    rig.poll_now();
    rig.clock().advance(past_override);
    CHECK(std::abs(driver->get_right_ascension() - 9.0) < 1e-9);
    CHECK(std::abs(driver->get_declination() - (-64.0)) < 1e-9);
    sc::set_status_poll_after_sample_hook_for_testing(rig.driver(), nullptr);

    // The next poll reads the handset (Dec only: the precise RA read is corrected against the last known RA).
    rig.poll_now();
    CHECK(std::abs(driver->get_declination() - (-67.490537)) < 1e-5);

    // A clock write is read back, not re-read from the handset.
    const auto when = std::chrono::system_clock::now() + seconds(3600);
    driver->set_utc_date(when);
    CHECK(std::abs(std::chrono::duration<double>(driver->get_utc_date() - when).count()) < 5.0);

    // A slew start flips Slewing at once, though the handset still answers "not slewing".
    CHECK_FALSE(driver->get_slewing());
    driver->slew_to_coordinates_async(2.0, 30.0);
    CHECK(driver->get_slewing());
    alpacacore::test::abort_slew_stepping(rig.clock(), *driver);  // verified on the task clock (#2412, #3202)
    CHECK_FALSE(driver->get_slewing());

    // A stop is read back at once: the frame still says the handset was slewing at the last poll.
    st->slewing = true;
    rig.poll_now();
    CHECK(driver->get_slewing());
    alpacacore::test::abort_slew_stepping(rig.clock(), *driver);  // verified on the task clock (#2412, #3202)
    CHECK_FALSE(driver->get_slewing());
    driver->set_connected(false);
}

TEST_CASE("SynScan snapshot - DeviceState TimeStamp is when the poll measured, not when it was asked",
          "[synscan][telescope][snapshot]") {
    TcpRig rig;
    auto* const driver = &rig.driver();
    REQUIRE(rig.fake().server.ok());
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    auto stamp = parse_timestamp(time_stamp_of(*driver));
    CHECK(std::abs(std::chrono::duration<double>(std::chrono::system_clock::now() - stamp).count()) < 1.0);

    // The poll stops while the task clock moves on 5 s (inside the 30 s bound, no fault latched): the stamp keeps
    // the age of the frame.
    rig.pause(true);
    rig.clock().advance(seconds(5));
    REQUIRE(driver->get_connected());
    stamp = parse_timestamp(time_stamp_of(*driver));
    const double age = std::chrono::duration<double>(std::chrono::system_clock::now() - stamp).count();
    CHECK(age > 4.5);
    CHECK(age < 5.5);
    rig.pause(false);
    driver->set_connected(false);
}

TEST_CASE("SynScan snapshot - past the staleness bound DeviceState is empty with no TimeStamp",
          "[synscan][telescope][snapshot]") {
    TcpRig rig;
    const auto& st = rig.fake().st;
    auto* const driver = &rig.driver();
    REQUIRE(rig.fake().server.ok());
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    rig.pause(true);
    CHECK(has_entry(*driver, "TimeStamp"));

    st->mute = true;
    for (int i = 0; i < 3; ++i) rig.poll_now();
    CHECK_FALSE(driver->get_link_fault().empty());
    CHECK(driver->get_connected());  // a young fault keeps Connected

    rig.clock().advance(alpacacore::util::kLinkStalenessBound + seconds(1));
    rig.poll_now();
    CHECK_FALSE(driver->get_connected());
    CHECK_FALSE(sc::SynScanProtocolWrapper::instance().is_connected());  // the loss from silence releases the port
    CHECK(driver->get_device_state().empty());
    CHECK_FALSE(has_entry(*driver, "TimeStamp"));
    try {
        (void)driver->get_right_ascension();
        FAIL("a lost link must refuse the read");
    } catch (const alpacacore::AlpacaException& e) {
        CHECK(e.error_code() == alpacacore::AlpacaError::NotConnected);
    }
    st->mute = false;

    // Decision 0009 point 4: Connected=true against a lost link relinks, on both entry points; it is not the
    // idempotent no-op.
    driver->set_connected(true);
    CHECK(driver->get_connected());
    CHECK(std::abs(driver->get_right_ascension() - 8.711749) < 1e-5);

    st->mute = true;
    for (int i = 0; i < 3; ++i) rig.poll_now();
    rig.clock().advance(alpacacore::util::kLinkStalenessBound + seconds(1));
    rig.poll_now();
    REQUIRE_FALSE(driver->get_connected());
    st->mute = false;
    driver->connect();  // the async route
    CHECK(alpacacore::test::settle_connected(*driver, true, seconds(10)));
    CHECK(driver->get_connected());
    CHECK(std::abs(driver->get_right_ascension() - 8.711749) < 1e-5);
    driver->set_connected(false);
}

// Falsified by: synscan_telescope_driver.cpp: delete the link_lost_at_.note(clock_.now()) call in the poll's on_lost
// (no stamp at the loss), and the link_lost_at_.consume() call in set_connected() before connect_session() (the stamp
// outlives the relink).
TEST_CASE("SynScan snapshot - a lost link is stamped once on the task clock and the next Connect clears it",
          "[synscan][telescope][snapshot][link-lost]") {
    TcpRig rig;
    auto* const driver = &rig.driver();
    REQUIRE(rig.fake().server.ok());
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    rig.pause(true);
    CHECK_FALSE(sc::consume_link_lost_at_for_testing(*driver).has_value());  // a young link has no stamp

    const auto lose = [&] {
        rig.fake().st->mute = true;
        for (int i = 0; i < 3; ++i) rig.poll_now();
        rig.clock().advance(alpacacore::util::kLinkStalenessBound + seconds(1));
        const auto lost_at = rig.clock().now();
        rig.poll_now();
        REQUIRE_FALSE(driver->get_connected());
        return lost_at;
    };

    // The loss is stamped; the Connect that relinks consumes it.
    lose();
    rig.clock().advance(seconds(5));
    rig.poll_now();
    rig.fake().st->mute = false;
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    rig.pause(true);
    CHECK_FALSE(sc::consume_link_lost_at_for_testing(*driver).has_value());

    // The first detection wins: a later poll while lost does not move the stamp.
    const auto lost_at = lose();
    rig.clock().advance(seconds(5));
    rig.poll_now();
    CHECK(sc::consume_link_lost_at_for_testing(*driver) == lost_at);
    CHECK_FALSE(sc::consume_link_lost_at_for_testing(*driver).has_value());
    driver->set_connected(false);
}

namespace {

// Mutes the handset until the latched fault outlives the staleness bound: Connected false, the fault text kept.
void lose_link(TcpRig& rig) {
    rig.fake().st->mute = true;
    for (int i = 0; i < 3; ++i) rig.poll_now();
    rig.clock().advance(alpacacore::util::kLinkStalenessBound + seconds(1));
    rig.poll_now();
    REQUIRE_FALSE(rig.driver().get_connected());
    REQUIRE_FALSE(rig.driver().get_link_fault().empty());
}

}  // namespace

// open-astro#1786: the default per-axis setters read the guide rate first, and that read threw the kept fault
// (DriverException) on a lost link, ahead of both the range check and NotConnected (decision 0009 rule 3).
TEST_CASE("SynScan snapshot - a lost link refuses a guide-rate write by its value first, then as NotConnected",
          "[synscan][telescope][snapshot]") {
    TcpRig rig;
    const auto& st = rig.fake().st;
    auto* const driver = &rig.driver();
    REQUIRE(rig.fake().server.ok());
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    rig.pause(true);
    driver->set_guide_rate({0.001, 0.002});
    lose_link(rig);

    for (const double bad : {2.0 * 15.0411 / 3600.0, -1.0}) {
        require_alpaca_error([&] { driver->set_guide_rate_right_ascension(bad); },
                             alpacacore::AlpacaError::InvalidValue);
        require_alpaca_error([&] { driver->set_guide_rate_declination(bad); }, alpacacore::AlpacaError::InvalidValue);
    }
    require_alpaca_error([&] { driver->set_guide_rate_right_ascension(0.003); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { driver->set_guide_rate_declination(0.003); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)driver->get_guide_rate(); }, alpacacore::AlpacaError::NotConnected);

    st->mute = false;
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(driver->get_guide_rate().ra == 0.001);
    CHECK(driver->get_guide_rate().dec == 0.002);
    driver->set_connected(false);
}

// Decision 0009 rule 3: the getters that serve no frame refuse a lost link as NotConnected, not with the fault text
// rule 5 keeps after the loss.
TEST_CASE("SynScan snapshot - a lost link refuses the getters that serve no frame as NotConnected",
          "[synscan][telescope][snapshot]") {
    TcpRig rig;
    const auto& st = rig.fake().st;
    auto* const driver = &rig.driver();
    REQUIRE(rig.fake().server.ok());
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    rig.pause(true);
    lose_link(rig);

    require_alpaca_error([&] { (void)driver->get_sidereal_time(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)driver->get_site_latitude(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)driver->get_site_longitude(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)driver->get_tracking_rate(); }, alpacacore::AlpacaError::NotConnected);
    st->mute = false;
    driver->set_connected(false);
}

// Decision 0009 rule 1: while Connected stays true on a young fault, a guide-rate read or write is refused with
// DriverException and stores nothing; a value out of range is still InvalidValue first; a good poll restores writes.
TEST_CASE("SynScan snapshot - a faulted link refuses guide-rate writes and reads and a good poll restores them",
          "[synscan][telescope][snapshot]") {
    TcpRig rig;
    const auto& st = rig.fake().st;
    auto* const driver = &rig.driver();
    REQUIRE(rig.fake().server.ok());
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    rig.pause(true);
    driver->set_guide_rate({0.001, 0.002});

    st->mute = true;
    for (int i = 0; i < 3; ++i) rig.poll_now();
    REQUIRE_FALSE(driver->get_link_fault().empty());
    REQUIRE(driver->get_connected());  // a young fault keeps Connected

    const auto fault = alpacacore::AlpacaError::DriverException;
    require_alpaca_error([&] { driver->set_guide_rate_right_ascension(0.003); }, fault);
    require_alpaca_error([&] { driver->set_guide_rate_declination(0.003); }, fault);
    require_alpaca_error([&] { driver->set_guide_rate({0.003, 0.003}); }, fault);
    require_alpaca_error([&] { (void)driver->get_guide_rate(); }, fault);
    require_alpaca_error([&] { driver->set_guide_rate_right_ascension(-1.0); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&] { driver->set_guide_rate_declination(-1.0); }, alpacacore::AlpacaError::InvalidValue);

    st->mute = false;
    rig.poll_now();
    REQUIRE(driver->get_link_fault().empty());
    CHECK(driver->get_guide_rate().ra == 0.001);  // the refused writes stored nothing
    CHECK(driver->get_guide_rate().dec == 0.002);
    driver->set_guide_rate_right_ascension(0.003);
    CHECK(driver->get_guide_rate().ra == 0.003);
    CHECK(driver->get_guide_rate().dec == 0.002);
    driver->set_connected(false);
}

// Decision 0009 rules 1 and 3 (open-astro#1786): the target pair is commanded state. A young fault refuses a read of
// a set target and a write with DriverException while Connected stays true; a lost link and an explicit disconnect are
// NotConnected; an out-of-range write is InvalidValue first; a refused write changes neither the value nor its flag.
TEST_CASE("SynScan snapshot - a faulted or lost link refuses the targets and the guide rate like the other reads",
          "[synscan][telescope][snapshot]") {
    TcpRig rig;
    const auto& st = rig.fake().st;
    auto* const driver = &rig.driver();
    REQUIRE(rig.fake().server.ok());
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    rig.pause(true);
    driver->set_target_right_ascension(5.0);  // declination stays unset
    driver->set_guide_rate({0.001, 0.002});

    st->mute = true;
    for (int i = 0; i < 3; ++i) rig.poll_now();
    REQUIRE_FALSE(driver->get_link_fault().empty());
    REQUIRE(driver->get_connected());  // a young fault keeps Connected

    const auto fault = alpacacore::AlpacaError::DriverException;
    const auto invalid = alpacacore::AlpacaError::InvalidValue;
    require_alpaca_error([&] { (void)driver->get_target_right_ascension(); }, fault);
    require_alpaca_error([&] { (void)driver->get_target_declination(); }, fault);
    require_alpaca_error([&] { driver->set_target_right_ascension(6.0); }, fault);
    require_alpaca_error([&] { driver->set_target_declination(10.0); }, fault);
    require_alpaca_error([&] { driver->set_target_right_ascension(25.0); }, invalid);
    require_alpaca_error([&] { driver->set_target_declination(95.0); }, invalid);

    st->mute = false;
    rig.poll_now();
    REQUIRE(driver->get_link_fault().empty());
    CHECK(driver->get_target_right_ascension() == 5.0);  // the refused writes stored nothing
    require_alpaca_error([&] { (void)driver->get_target_declination(); }, alpacacore::AlpacaError::ValueNotSet);
    driver->set_target_declination(10.0);
    CHECK(driver->get_target_declination() == 10.0);
    CHECK(driver->get_target_right_ascension() == 5.0);

    lose_link(rig);
    const auto lost = alpacacore::AlpacaError::NotConnected;
    require_alpaca_error([&] { (void)driver->get_target_right_ascension(); }, lost);
    require_alpaca_error([&] { (void)driver->get_target_declination(); }, lost);
    require_alpaca_error([&] { driver->set_target_right_ascension(6.0); }, lost);
    require_alpaca_error([&] { driver->set_target_declination(11.0); }, lost);
    require_alpaca_error([&] { driver->set_target_right_ascension(25.0); }, invalid);
    st->mute = false;
    driver->set_connected(false);
}

// A connected driver answers; after an explicit disconnect the guide rate and the targets are NotConnected, and the
// rate written while connected is what the next connect serves.
TEST_CASE("SynScan snapshot - an explicit disconnect refuses the guide rate and the targets",
          "[synscan][telescope][snapshot]") {
    TcpRig rig;
    auto* const driver = &rig.driver();
    REQUIRE(rig.fake().server.ok());
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    rig.pause(true);
    driver->set_guide_rate({0.001, 0.002});
    driver->set_target_right_ascension(5.0);
    CHECK(driver->get_guide_rate().ra == 0.001);
    CHECK(driver->get_target_right_ascension() == 5.0);

    driver->set_connected(false);
    const auto lost = alpacacore::AlpacaError::NotConnected;
    require_alpaca_error([&] { (void)driver->get_guide_rate(); }, lost);
    require_alpaca_error([&] { (void)driver->get_target_right_ascension(); }, lost);
    require_alpaca_error([&] { driver->set_target_declination(10.0); }, lost);
    require_alpaca_error([&] { driver->set_guide_rate_right_ascension(0.003); }, lost);
    require_alpaca_error([&] { driver->set_guide_rate_right_ascension(-1.0); }, alpacacore::AlpacaError::InvalidValue);
}

TEST_CASE("SynScan snapshot - a pointing state that is neither E nor W reads as pierUnknown, not an error",
          "[synscan][telescope][snapshot]") {
    TcpRig rig;
    const auto& st = rig.fake().st;
    auto* const driver = &rig.driver();
    st->pier = 'X';
    REQUIRE(rig.fake().server.ok());
    REQUIRE(rig.connect());
    REQUIRE(driver->get_connected());

    const int before = st->transactions.load();
    CHECK(driver->get_side_of_pier() == -1);
    bool found = false;
    for (const auto& entry : driver->get_device_state()) {
        if (entry.name == "SideOfPier") {
            found = true;
            CHECK(std::get<int>(entry.value) == -1);
        }
    }
    CHECK(found);
    CHECK(st->transactions.load() == before);
    driver->set_connected(false);
}

TEST_CASE("SynScan snapshot - a slewing re-read that finds no change does not drop the poll's frame",
          "[synscan][telescope][snapshot]") {
    TcpRig rig;
    const auto& st = rig.fake().st;
    auto* const driver = &rig.driver();
    REQUIRE(rig.fake().server.ok());
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    rig.pause(true);
    st->slewing = true;
    rig.poll_now();  // the frame says: slewing
    REQUIRE(driver->get_slewing());

    // A slew loop or the Park hook re-reads L every 250 ms while the poll samples. Here the PulseGuide gate makes
    // that read between the tick's sample and its publish, and finds the slew still running: no change to the
    // frame, so the tick's measurement must still publish. Before the fix every such read dropped it, and during a
    // GOTO the position stayed at its pre-slew value.
    rig.clock().advance(seconds(5));
    std::atomic<bool> once{false};
    sc::set_status_poll_after_sample_hook_for_testing(rig.driver(), [&] {
        if (once.exchange(true)) return;
        try {
            driver->pulse_guide(2, 500);
        } catch (const alpacacore::AlpacaException&) {  // NOLINT(bugprone-empty-catch): refused mid-slew, as intended
        }
    });
    rig.poll_now();
    sc::set_status_poll_after_sample_hook_for_testing(rig.driver(), nullptr);
    REQUIRE(once.load());
    const auto stamp = parse_timestamp(time_stamp_of(*driver));
    CHECK(std::chrono::duration<double>(std::chrono::system_clock::now() - stamp).count() < 1.0);
    st->slewing = false;
    driver->set_connected(false);
}

TEST_CASE("SynScan snapshot - a getter does not wait while the poll retries an unread site",
          "[synscan][telescope][snapshot]") {
    // An unparseable `w`: the site stays unread and the poll's slow tick retries it. The timeout is above the 400 ms
    // `w` stall below, so the late reply is not left on the wire.
    TcpRig rig(1000, false);
    const auto& st = rig.fake().st;
    auto* const driver = &rig.driver();
    REQUIRE(rig.fake().server.ok());
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    rig.pause(true);
    rig.clock().advance(seconds(3));  // past the site retry delay

    st->w_latency_ms = 400;
    std::thread tick([&] { rig.poll_now(); });
    const auto entered_by = std::chrono::steady_clock::now() + seconds(5);
    while (!st->w_entered.load() && std::chrono::steady_clock::now() < entered_by) {
        std::this_thread::sleep_for(milliseconds(1));
    }
    REQUIRE(st->w_entered.load());
    CHECK(timed([&] { (void)driver->get_slewing(); }) < milliseconds(200));  // the `w` exchange takes 400 ms
    tick.join();
    st->w_latency_ms = 0;
    driver->set_connected(false);
}

TEST_CASE("SynScan snapshot - a site getter does not hold the driver while the handset ignores w",
          "[synscan][telescope][snapshot]") {
    constexpr int kTimeoutMs = 600;
    for (int round = 0; round < 3; ++round) {
        TcpRig rig(kTimeoutMs, false);
        const auto& st = rig.fake().st;
        auto* const driver = &rig.driver();
        REQUIRE(rig.fake().server.ok());
        driver->set_connected(true);
        REQUIRE(driver->get_connected());
        rig.pause(true);
        rig.poll_now();
        st->w_silent = true;
        st->w_entered = false;
        rig.clock().advance(seconds(3));  // past the site retry delay
        const int w_before = st->w_count.load();

        std::thread site([&] {
            try {
                (void)(round % 2 == 0 ? driver->get_site_latitude() : driver->get_site_longitude());
            } catch (const alpacacore::AlpacaException&) {  // the unread site refuses; only the wait is measured
            }
        });
        // Wait until the site read reached the handset, or finished without sending (the fixed driver).
        const auto by = std::chrono::steady_clock::now() + milliseconds(200);
        while (!st->w_entered.load() && std::chrono::steady_clock::now() < by) {
            std::this_thread::sleep_for(milliseconds(1));
        }
        CHECK(timed([&] { (void)driver->get_right_ascension(); }) < milliseconds(kTimeoutMs / 3));
        CHECK(timed([&] { (void)driver->get_device_state(); }) < milliseconds(kTimeoutMs / 3));
        site.join();
        CHECK(st->w_count.load() == w_before);  // no handset transaction from a getter
        driver->set_connected(false);
    }
}

TEST_CASE("SynScan snapshot - an unread site refuses SiteLatitude and SiteLongitude as not known yet",
          "[synscan][telescope][snapshot]") {
    TcpRig rig(300, false);
    const auto& st = rig.fake().st;
    auto* const driver = &rig.driver();
    st->w_silent = true;
    REQUIRE(rig.fake().server.ok());
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    rig.pause(true);
    for (const auto& read : {std::function<void()>([&] { (void)driver->get_site_latitude(); }),
                             std::function<void()>([&] { (void)driver->get_site_longitude(); })}) {
        try {
            read();
            FAIL("an unread site must not read as 0.0");
        } catch (const alpacacore::AlpacaException& e) {
            CHECK(e.error_code() == alpacacore::AlpacaError::ValueNotSet);
            CHECK(std::string(e.what()).find("not known yet") != std::string::npos);
        }
    }
    driver->set_connected(false);
}

TEST_CASE("SynScan snapshot - a poll retry of the site read that fails leaves the site unread",
          "[synscan][telescope][snapshot]") {
    TcpRig rig(300, false);
    const auto& st = rig.fake().st;
    auto* const driver = &rig.driver();
    st->w_silent = true;
    REQUIRE(rig.fake().server.ok());
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    rig.pause(true);
    const int w_before = st->w_count.load();
    rig.clock().advance(seconds(3));  // past the site retry delay
    for (int tick = 0; tick < 4; ++tick) {
        rig.poll_now();  // a full sample, which retries the site, comes every fourth tick
    }
    CHECK(st->w_count.load() > w_before);
    require_alpaca_error([&] { (void)driver->get_site_latitude(); }, alpacacore::AlpacaError::ValueNotSet);
    require_alpaca_error([&] { (void)driver->get_site_longitude(); }, alpacacore::AlpacaError::ValueNotSet);
    driver->set_connected(false);
}

TEST_CASE("SynScan snapshot - a connect whose site read failed sends no second w in the same connect",
          "[synscan][telescope][snapshot]") {
    TcpRig rig(300, false);
    const auto& st = rig.fake().st;
    auto* const driver = &rig.driver();
    st->w_silent = true;
    st->w_advances = &rig.clock();  // the failed `w` itself takes longer than the retry delay
    REQUIRE(rig.fake().server.ok());
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(st->w_count.load() == 1);  // a second `w` would cost the connect one more response timeout
    driver->set_connected(false);
}

bool site_served(const alpacacore::TelescopeDriver& driver) {
    try {
        (void)driver.get_site_latitude();
        return true;
    } catch (const alpacacore::AlpacaException&) {
        return false;
    }
}

// SetPark on an equatorial mount saves an hour angle, so it tries an unread site again, no more than once per retry
// delay and never while a slew body owns the wire.
TEST_CASE("SynScan snapshot - SetPark reads an unread site once the retry delay has passed",
          "[synscan][telescope][snapshot]") {
    TcpRig rig(300, false);
    const auto& st = rig.fake().st;
    auto* const driver = &rig.driver();
    st->w_silent = true;
    REQUIRE(rig.fake().server.ok());
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    rig.pause(true);
    REQUIRE_FALSE(site_served(*driver));
    st->w_silent = false;
    st->w_site = true;
    rig.clock().advance(seconds(3));  // past the site retry delay
    const int w_before = st->w_count.load();
    driver->set_park();
    CHECK(st->w_count.load() == w_before + 1);
    CHECK(site_served(*driver));
    driver->set_connected(false);
}

TEST_CASE("SynScan snapshot - two SetParks within the retry delay send one site read",
          "[synscan][telescope][snapshot]") {
    TcpRig rig(300, false);
    const auto& st = rig.fake().st;
    auto* const driver = &rig.driver();
    st->w_silent = true;
    REQUIRE(rig.fake().server.ok());
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    rig.pause(true);
    rig.clock().advance(seconds(3));  // past the site retry delay
    const int w_before = st->w_count.load();
    driver->set_park();
    driver->set_park();
    CHECK(st->w_count.load() == w_before + 1);
    driver->set_connected(false);
}

TEST_CASE("SynScan snapshot - SetPark during a slew sends no site read behind the slew",
          "[synscan][telescope][snapshot]") {
    TcpRig rig(300, false);
    const auto& st = rig.fake().st;
    auto* const driver = &rig.driver();
    st->w_silent = true;
    REQUIRE(rig.fake().server.ok());
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    rig.pause(true);
    rig.clock().advance(seconds(3));  // past the site retry delay, so only the running slew keeps the read away
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(5.5, 20.0));  // the body waits out the start hold
    const int w_before = st->w_count.load();
    driver->set_park();
    CHECK(st->w_count.load() == w_before);
    driver->set_connected(false);
}

TEST_CASE("SynScan snapshot - a configured, handset-read or set site is served", "[synscan][telescope][snapshot]") {
    {
        TcpRig rig;  // configured site
        auto* const driver = &rig.driver();
        REQUIRE(rig.fake().server.ok());
        driver->set_connected(true);
        REQUIRE(driver->get_connected());
        CHECK(driver->get_site_latitude() == Catch::Approx(-33.856784));
        CHECK(driver->get_site_longitude() == Catch::Approx(151.215297));
        driver->set_connected(false);
    }
    {
        TcpRig rig(300, false);  // read from the handset at connect
        const auto& st = rig.fake().st;
        auto* const driver = &rig.driver();
        st->w_site = true;
        REQUIRE(rig.fake().server.ok());
        driver->set_connected(true);
        REQUIRE(driver->get_connected());
        rig.pause(true);
        CHECK(driver->get_site_latitude() == Catch::Approx(-(33.0 + 51.0 / 60.0 + 24.0 / 3600.0)));
        CHECK(driver->get_site_longitude() == Catch::Approx(151.0 + 12.0 / 60.0 + 54.0 / 3600.0));
        driver->set_site_latitude(51.477833);
        driver->set_site_longitude(-0.0015);
        CHECK(driver->get_site_latitude() == Catch::Approx(51.477833));
        CHECK(driver->get_site_longitude() == Catch::Approx(-0.0015));
        driver->set_connected(false);
    }
    {
        // The poll retries an unread site and the getters then serve it.
        TcpRig rig(300, false);
        const auto& st = rig.fake().st;
        auto* const driver = &rig.driver();
        st->w_site = false;
        REQUIRE(rig.fake().server.ok());
        driver->set_connected(true);
        REQUIRE(driver->get_connected());
        rig.pause(true);
        require_alpaca_error([&] { (void)driver->get_site_latitude(); }, alpacacore::AlpacaError::ValueNotSet);
        st->w_site = true;
        rig.clock().advance(seconds(3));  // past the site retry delay
        for (int tick = 0; tick < 20 && !site_served(*driver); ++tick) {
            rig.poll_now();
        }
        CHECK(driver->get_site_latitude() == Catch::Approx(-(33.0 + 51.0 / 60.0 + 24.0 / 3600.0)));
        CHECK(driver->get_site_longitude() == Catch::Approx(151.0 + 12.0 / 60.0 + 54.0 / 3600.0));
        driver->set_connected(false);
        // Disconnected, the getters refuse before anything else, like the other reads.
        require_alpaca_error([&] { (void)driver->get_site_latitude(); }, alpacacore::AlpacaError::NotConnected);
    }
}

TEST_CASE("SynScan snapshot - DestinationSideOfPier with no site refuses a faulted link like the other reads",
          "[synscan][telescope][snapshot]") {
    TcpRig rig(300, false);
    const auto& st = rig.fake().st;
    auto* const driver = &rig.driver();
    REQUIRE(rig.fake().server.ok());
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    rig.pause(true);
    CHECK(driver->get_destination_side_of_pier(6.0, 10.0) == 1);  // the frame's handset E: pierWest

    st->mute = true;
    for (int i = 0; i < 3; ++i) rig.poll_now();
    REQUIRE_FALSE(driver->get_link_fault().empty());
    try {
        (void)driver->get_destination_side_of_pier(6.0, 10.0);
        FAIL("a faulted link must refuse DestinationSideOfPier");
    } catch (const alpacacore::AlpacaException& e) {
        CHECK(e.error_code() == alpacacore::AlpacaError::DriverException);
    }
    st->mute = false;
    driver->set_connected(false);
}

// Without a site, DestinationSideOfPier reads `w` with mutex_ released. A reset met there is a lost link (decision 0009
// rule 2a), so the frame read after it answers NotConnected, not the pier side of the last frame.
TEST_CASE("SynScan snapshot - DestinationSideOfPier with no site answers NotConnected when its site read meets a reset",
          "[synscan][telescope][snapshot]") {
    TcpRig rig(300, false);
    auto* const driver = &rig.driver();
    REQUIRE(rig.fake().server.ok());
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    rig.pause(true);
    CHECK(driver->get_destination_side_of_pier(6.0, 10.0) == 1);  // the frame's handset E: pierWest
    rig.clock().advance(seconds(3));                              // past the site retry delay: the next call reads `w`
    REQUIRE(rig.fake().server.drop_connections());
    std::string message;
    CHECK(alpacacore::test::error_code_of([&] { (void)driver->get_destination_side_of_pier(6.0, 10.0); }, &message) ==
          static_cast<int>(alpacacore::AlpacaError::NotConnected));
    INFO(message);
    driver->set_connected(false);
}

TEST_CASE("SynScan snapshot - PulseGuide refuses while the handset slews even when the frame is older",
          "[synscan][telescope][snapshot]") {
    TcpRig rig;
    const auto& st = rig.fake().st;
    auto* const driver = &rig.driver();
    REQUIRE(rig.fake().server.ok());
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    rig.pause(true);
    rig.poll_now();  // the frame says: not slewing
    CHECK_FALSE(driver->get_slewing());

    st->slewing = true;  // a keypad slew the frame has not seen yet
    try {
        driver->pulse_guide(2, 500);  // west
        FAIL("PulseGuide was accepted while the handset reported a slew");
    } catch (const alpacacore::AlpacaException& e) {
        CHECK(e.error_code() == alpacacore::AlpacaError::InvalidOperation);
    }
    driver->set_connected(false);
}

// A GOTO cancels and joins the slew slot before it starts. The status poll must outlive that: a poll joined by the
// first GOTO of a session and never restarted freezes every read at the slew-end frame, stops the link-fault latch
// and the site retry, and leaves the landing hunt waiting for a tick that never comes.
TEST_CASE("SynScan snapshot - the status poll keeps ticking after an async and a sync GOTO",
          "[synscan][telescope][snapshot]") {
    TcpRig rig;
    const auto& st = rig.fake().st;
    auto* const driver = &rig.driver();
    REQUIRE(rig.fake().server.ok());
    REQUIRE(rig.connect());  // the poll is parked on the task clock
    REQUIRE(driver->get_connected());

    // The slew body waits on the task clock (the 2 s start grace, the landing hunt): step it until Slewing drops,
    // then let the slew-end publish and the thread finish (no transaction for 300 ms of wall time).
    const auto wait_slew_end = [&](const std::atomic<bool>& caller_done) {
        const auto deadline = std::chrono::steady_clock::now() + seconds(10);
        while ((driver->get_slewing() || !caller_done.load()) && std::chrono::steady_clock::now() < deadline) {
            rig.clock().advance(milliseconds(250));
            std::this_thread::sleep_for(milliseconds(10));
        }
        if (driver->get_slewing() || !caller_done.load()) return false;
        int seen = st->transactions.load();
        auto quiet_since = std::chrono::steady_clock::now();
        while (std::chrono::steady_clock::now() - quiet_since < milliseconds(300)) {
            std::this_thread::sleep_for(milliseconds(10));
            const int now = st->transactions.load();
            if (now != seen) {
                seen = now;
                quiet_since = std::chrono::steady_clock::now();
            }
            if (std::chrono::steady_clock::now() > deadline) return false;
        }
        return true;
    };
    const auto poll_ticks_once = [&] {
        const int before = st->transactions.load();
        rig.clock().advance(seconds(1));
        const auto deadline = std::chrono::steady_clock::now() + seconds(2);
        while (st->transactions.load() == before && std::chrono::steady_clock::now() < deadline) {
            std::this_thread::sleep_for(milliseconds(10));
        }
        return st->transactions.load() > before;
    };

    std::atomic<bool> returned{true};
    driver->slew_to_coordinates_async(2.0, 30.0);  // the handset lands on the aim: the body ends after the hunt
    REQUIRE(wait_slew_end(returned));
    CHECK(rig.clock().wait_for_waiters(1, milliseconds(3000)));  // the poll is parked again, not joined for good
    CHECK(poll_ticks_once());

    // The sync form blocks its caller on the task clock: run it on a thread and step the clock from here.
    returned = false;
    std::thread sync_slew([&] {
        driver->slew_to_coordinates(3.0, 20.0);
        returned = true;
    });
    const bool sync_ended = wait_slew_end(returned);
    sync_slew.join();
    REQUIRE(sync_ended);
    CHECK(rig.clock().wait_for_waiters(1, milliseconds(3000)));
    CHECK(poll_ticks_once());
    driver->set_connected(false);
}

namespace {
// Hold the same real handshake reply for every measured read. A getter waiting on the wire or the connect lock
// cannot finish until that reply goes out. Even a preempted measurement must finish before its release.
void check_getters_during_connect(std::initializer_list<std::size_t> selected) {
    alpacacore::test::Latch handshake;
    std::atomic<bool> replied{false};
    TcpRig rig(3000);
    REQUIRE(rig.fake().server.ok());
    const auto& st = rig.fake().st;
    st->on_third_request = [&] {
        handshake.block();
        replied = true;
    };
    auto& driver = rig.driver();
    auto connecting = std::async(std::launch::async, [&] { driver.set_connected(true); });
    REQUIRE(handshake.wait_entered());
    const std::array<std::function<void()>, 4> reads{
        [&] { (void)driver.get_tracking(); }, [&] { (void)driver.get_guide_rate(); },
        [&] { (void)driver.get_at_park(); }, [&] { (void)driver.get_is_pulse_guiding(); }};
    for (const auto which : selected) {
        CAPTURE(which);
        const auto read = [&] {
            try {
                reads.at(which)();
            } catch (const alpacacore::AlpacaException&) {  // NotConnected or an unknown state is an answer too.
            }
        };
        rusage before{}, after{};
        REQUIRE(::getrusage(RUSAGE_THREAD, &before) == 0);
        auto elapsed = timed(read);
        REQUIRE(::getrusage(RUSAGE_THREAD, &after) == 0);
        // On a loaded board the OS can take the CPU away for the whole 20 ms. Allow one new measurement only if
        // the kernel recorded an involuntary context switch. The same reply must still be held across both calls.
        if (elapsed >= kGetterBudget && after.ru_nivcsw > before.ru_nivcsw) elapsed = timed(read);
        CHECK(elapsed < kGetterBudget);
        CHECK_FALSE(replied.load());
        CHECK(st->transactions.load() == 3);
    }
    handshake.release();
    REQUIRE_NOTHROW(connecting.get());
    driver.set_connected(false);
}
}  // namespace

TEST_CASE("SynScan snapshot - Tracking and GuideRate do not wait for a connect that is in flight",
          "[synscan][telescope][snapshot][connect]") {
    check_getters_during_connect({0, 1, 2, 3});
}

TEST_CASE("SynScan snapshot - each no-I/O getter alone is in budget while a connect is in flight",
          "[synscan][telescope][snapshot][connect]") {
    const auto which = GENERATE(0u, 1u, 2u, 3u);
    check_getters_during_connect({which});
}

// A full status tick that is mid-exchange on a slow link: the disconnect ends it between exchanges instead of joining
// the whole tick (5 exchanges at 1.2 s = 6 s here), so it returns within 5 s. The ticks are stepped on the task clock
// so the full one is in flight whether the poll runs its first tick at once or after one period.
TEST_CASE("SynScan snapshot - set_connected(false) returns within 5 s with a status tick mid-exchange",
          "[synscan][telescope][snapshot][connect]") {
    TcpRig rig(3000);
    const auto& st = rig.fake().st;
    auto* const driver = &rig.driver();
    REQUIRE(rig.fake().server.ok());
    // Every fourth tick is a full one and the first tick of the session is full: three short ticks, then the full one.
    REQUIRE(rig.connect());  // the poll is parked on the task clock
    rig.tick(3);
    st->latency_ms = 1200;
    const int before = st->transactions.load();
    rig.clock().advance(seconds(1));
    const auto deadline = std::chrono::steady_clock::now() + seconds(2);
    while (st->transactions.load() == before && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(milliseconds(5));
    }
    REQUIRE(st->transactions.load() > before);  // the full tick is inside its first exchange
    const auto elapsed = timed([&] { driver->set_connected(false); });
    CHECK(elapsed < seconds(5));
}

// A disconnect that aborts a full tick mid-exchange makes the probe throw, which the module counts as a failure: with
// two failed ticks just before, that is the third and latches a fault. The reset in the teardown clears it before
// Connected reads false, so a relink never starts with the old fault.
TEST_CASE("SynScan snapshot - a probe aborted by the disconnect leaves no fault behind",
          "[synscan][telescope][snapshot][connect]") {
    TcpRig rig(3000);
    const auto& st = rig.fake().st;
    auto* const driver = &rig.driver();
    REQUIRE(rig.fake().server.ok());
    REQUIRE(rig.connect());
    REQUIRE(driver->get_connected());
    rig.tick();  // tick 1 answers
    st->garbage = true;
    rig.tick();  // ticks 2 and 3 fail: two in a row, below the threshold of three
    rig.tick();
    REQUIRE(driver->get_link_fault().empty());
    st->garbage = false;
    st->latency_ms = 1200;
    const int before = st->transactions.load();
    rig.clock().advance(kPollPeriod);  // tick 4 is a full one
    const auto deadline = std::chrono::steady_clock::now() + seconds(2);
    while (st->transactions.load() == before && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(milliseconds(5));
    }
    REQUIRE(st->transactions.load() > before);  // the full tick is inside its first exchange
    driver->set_connected(false);
    CHECK(driver->get_link_fault().empty());
}

// A handset that answers the echo and the firmware query but nothing else still connects: the first probe returns an
// all-unknown frame, so the getters say "not known yet" instead of the connect failing.
TEST_CASE("SynScan snapshot - a handset that answers only the echo still connects with nothing known yet",
          "[synscan][telescope][snapshot][connect]") {
    TcpRig rig;
    const auto& st = rig.fake().st;
    auto* const driver = &rig.driver();
    st->mute = true;
    REQUIRE(rig.fake().server.ok());
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    for (const auto& read : {std::function<void()>([&] { (void)driver->get_tracking(); }),
                             std::function<void()>([&] { (void)driver->get_right_ascension(); })}) {
        try {
            read();
            FAIL("a read nothing answered must not return a value");
        } catch (const alpacacore::AlpacaException& e) {
            CHECK(e.error_code() == alpacacore::AlpacaError::DriverException);
        }
    }
    CHECK(driver->get_link_fault().empty());  // the seeding probe is not a failure
    st->mute = false;
    driver->set_connected(false);
}

// Two pulse bodies and a full tick in flight at 1.2 s per reply: the bodies' stops are blind writes that do not wait
// for the slow replies, and the tick ends between exchanges, so the disconnect fits in 5 s.
TEST_CASE("SynScan snapshot - set_connected(false) returns within 5 s with two pulse bodies and a tick in flight",
          "[synscan][telescope][snapshot][connect]") {
    TcpRig rig(3000);
    const auto& st = rig.fake().st;
    auto* const driver = &rig.driver();
    REQUIRE(rig.fake().server.ok());
    REQUIRE(rig.connect());
    REQUIRE(driver->get_connected());
    driver->pulse_guide(2, 60000);  // RA axis
    driver->pulse_guide(0, 60000);  // Dec axis
    rig.tick(3);
    st->latency_ms = 1200;
    const int before = st->transactions.load();
    rig.clock().advance(kPollPeriod);  // tick 4 is a full one
    const auto deadline = std::chrono::steady_clock::now() + seconds(2);
    while (st->transactions.load() == before && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(milliseconds(5));
    }
    REQUIRE(st->transactions.load() > before);
    const auto elapsed = timed([&] { driver->set_connected(false); });
    CHECK(elapsed < seconds(5));
}

// open-astro#2070: the wrapper holds its lock across a reply read, and the disconnect used to queue behind it, so a
// silent handset at the default 5 s response timeout held set_connected(false) for the whole timeout (more with the
// joins behind it). The disconnect now interrupts the read in flight: it returns at once, the aborted read leaves no
// fault and no loss reason, and a Connect to a handset that answers again works. Both transports.
namespace {

// The response timeout the ConnectionInfo default gives, which both rigs below are built with.
const int kDefaultResponseTimeoutMs = sc::ConnectionInfo{}.response_timeout_ms;

template <typename Rig>
void disconnect_interrupts_a_silent_read(Rig& rig) {
    const auto& st = rig.fake().st;
    auto* const driver = &rig.driver();
    REQUIRE(rig.timeout_ms == 5000);  // the default, not a test-shortened one
    REQUIRE(rig.connect());           // the poll is parked on the task clock
    REQUIRE(driver->get_connected());
    st->mute = true;
    const int before = st->transactions.load();
    rig.clock().advance(kPollPeriod);  // the next tick sends `L`, which the handset never answers
    const auto deadline = std::chrono::steady_clock::now() + seconds(2);
    while (st->transactions.load() == before && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(milliseconds(5));
    }
    REQUIRE(st->transactions.load() > before);       // the poll is inside its read
    std::this_thread::sleep_for(milliseconds(100));  // real time: let the read settle into its wait
    const auto elapsed = timed([&] { driver->set_connected(false); });
    CHECK(elapsed < seconds(1));
    CHECK_FALSE(driver->get_connected());
    CHECK(driver->get_link_fault().empty());
    CHECK(sc::SynScanProtocolWrapper::instance().link_fault().empty());

    st->mute = false;
    driver->set_connected(true);
    CHECK(driver->get_connected());
    CHECK(driver->get_link_fault().empty());
    driver->set_connected(false);
}

}  // namespace

TEST_CASE("SynScan snapshot - a disconnect interrupts a read a silent handset never answers (TCP)",
          "[synscan][telescope][snapshot][connect]") {
    TcpRig rig(kDefaultResponseTimeoutMs);
    REQUIRE(rig.fake().server.ok());
    disconnect_interrupts_a_silent_read(rig);
}

TEST_CASE("SynScan snapshot - a disconnect interrupts a read a silent handset never answers (serial)",
          "[synscan][telescope][snapshot][connect]") {
    SerialRig rig(false, kDefaultResponseTimeoutMs);
    ReleasePort release_port{rig.driver()};
    disconnect_interrupts_a_silent_read(rig);
}

// The wrapper is one per process: only a driver with a session of its own raises its interrupt (#2070). A second
// SynScan device that never connected, disconnected or destroyed while the first one's exchange is on the wire, must
// leave that exchange to finish, or the connected mount takes a failed read for another device's teardown. The
// exchange is a direct wrapper call, the same read the connected driver's poll and bodies make.
TEST_CASE("SynScan snapshot - a never-connected second device's teardown leaves the connected one's read alone",
          "[synscan][telescope][snapshot][connect]") {
    TcpRig rig(kDefaultResponseTimeoutMs);
    const auto& st = rig.fake().st;
    auto* const connected = &rig.driver();
    REQUIRE(rig.fake().server.ok());
    REQUIRE(rig.connect());  // the poll is parked on the task clock and sends nothing
    REQUIRE(connected->get_connected());
    // The rig owns one driver: the second is built by the rig's factory, on the same handset and clock, as device 1.
    // Keep it declared after the rig: it is then destroyed first, while the handset and clock it was built on live.
    auto never_connected = make_tcp_driver(rig.fake(), rig.clock(), rig.timeout_ms, true, 1);
    // A raised interrupt would last only as long as this teardown, far less than one read slice: hold the teardown
    // where it has decided, so a wrongly raised interrupt is still up while the read below waits.
    sc::set_closing_hook_for_testing(*never_connected, [] { std::this_thread::sleep_for(milliseconds(300)); });

    st->latency_ms = 800;  // the exchange below is on the wire for 800 ms
    const int before = st->transactions.load();
    std::atomic<bool> threw{false};
    std::thread exchange([&threw] {
        try {
            (void)sc::SynScanProtocolWrapper::instance().is_goto_in_progress();
        } catch (const std::exception&) {
            threw = true;
        }
    });
    const auto deadline = std::chrono::steady_clock::now() + seconds(2);
    while (st->transactions.load() == before && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(milliseconds(5));
    }
    REQUIRE(st->transactions.load() > before);       // the read is waiting for the slow reply
    std::this_thread::sleep_for(milliseconds(100));  // real time: let the read settle into its wait

    SECTION("Disconnect") { never_connected->set_connected(false); }
    SECTION("destruction") { never_connected.reset(); }
    exchange.join();
    CHECK_FALSE(threw.load());
    CHECK(connected->get_connected());
    CHECK(connected->get_link_fault().empty());
    CHECK(sc::SynScanProtocolWrapper::instance().link_fault().empty());
    st->latency_ms = 0;
    connected->set_connected(false);
}

// open-astro#2070 for the destructor: it raises the wrapper interrupt before it joins the poll, so a poll read in
// flight on a silent handset ends at once instead of after the response timeout.
TEST_CASE("SynScan snapshot - destroying a connected driver interrupts a read a silent handset never answers",
          "[synscan][telescope][snapshot][connect]") {
    FakeTaskClock clock;
    TcpHandset fake;
    REQUIRE(fake.server.ok());
    auto driver = make_tcp_driver(fake, clock, kDefaultResponseTimeoutMs, true);
    REQUIRE(alpacacore::test::connect_and_park(*driver, clock, kSettle));
    fake.st->mute = true;
    const int before = fake.st->transactions.load();
    clock.advance(kPollPeriod);  // the next tick sends `L`, which the handset never answers
    const auto deadline = std::chrono::steady_clock::now() + seconds(2);
    while (fake.st->transactions.load() == before && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(milliseconds(5));
    }
    REQUIRE(fake.st->transactions.load() > before);  // the poll is inside its read
    std::this_thread::sleep_for(milliseconds(100));  // real time: let the read settle into its wait
    const auto elapsed = timed([&] { driver.reset(); });
    CHECK(elapsed < seconds(1));
}

// Decision 0009 rule 2a (issue #1723): a pulled cable loses a serial link at once. The handset answers on a pty behind
// a by-id style link (ReplugPort), so a case pulls the cable mid-exchange (PtyResponder::unplug_on) or while idle
// (unplug) and plugs a new handset in under the same name. The driver runs on a FakeTaskClock, as above.
namespace {

namespace err = alpacacore::AlpacaError;
using alpacacore::test::require_alpaca_error;

constexpr auto kAtOnce = milliseconds(kLinkReadTimeoutMs / 2);

std::function<bool(const std::string&)> on_command(char command) {
    return [command](const std::string& chunk) { return !chunk.empty() && chunk[0] == command; };
}

// The first exchange after a GOTO (`r`) that is not itself one: the motion body's first completion read.
std::function<bool(const std::string&)> after_goto() {
    auto seen = std::make_shared<bool>(false);
    return [seen](const std::string& chunk) {
        if (!chunk.empty() && chunk[0] == 'r') {
            *seen = true;
            return false;
        }
        return *seen;
    };
}

// Rule 3: Connected false, operations NotConnected, DeviceState empty, the port released.
void check_lost(alpacacore::TelescopeDriver& driver) {
    CHECK_FALSE(driver.get_connected());
    CHECK_FALSE(sc::SynScanProtocolWrapper::instance().is_connected());
    CHECK(driver.get_device_state().empty());
    require_alpaca_error([&] { (void)driver.get_right_ascension(); }, err::NotConnected);
    require_alpaca_error([&] { (void)driver.get_slewing(); }, err::NotConnected);
    require_alpaca_error([&] { (void)driver.get_at_park(); }, err::NotConnected);
    require_alpaca_error([&] { (void)driver.get_tracking(); }, err::NotConnected);
}

}  // namespace

TEST_CASE("SynScan Link - a cable pulled during a command loses the link at once and Connect reopens it",
          "[synscan][telescope][unit][fake][link-lost]") {
    SerialRig rig;
    ReleasePort release_port{rig.driver()};
    auto& driver = rig.driver();
    connect_serial(rig);
    const double ra_at_connect = driver.get_right_ascension();

    rig.fake().handset->unplug_on(on_command('T'));  // the tracking write's '#' never comes: the cable is pulled first
    const auto took = timed([&] { require_alpaca_error([&] { driver.set_tracking(false); }, err::NotConnected); });
    CHECK(took < kAtOnce);
    check_lost(driver);
    const std::string reason = driver.get_link_fault();
    CHECK(reason.find("serial link lost (hangup)") != std::string::npos);

    // Rule 4: nothing relinks on its own. The poll body ends at its next tick and time reopens nothing.
    rig.fake().replug();
    rig.pause(false);
    advance_settled(rig, seconds(10));
    CHECK(rig.clock().waiter_count() == 0);  // the poll body has ended
    CHECK(rig.fake().handset->received().empty());
    CHECK_FALSE(driver.get_connected());
    CHECK(driver.get_link_fault() == reason);  // rule 5: kept until the next Connect or Disconnect

    // The client's Connect reopens the replugged port without a Disconnect first, and clears the reason.
    driver.set_connected(true);
    CHECK(driver.get_connected());
    CHECK(driver.get_link_fault().empty());
    CHECK(std::abs(driver.get_right_ascension() - ra_at_connect) < 1e-9);
}

// A Disconnect over the lost link ends the dead session, so the next Connect finds nothing to tear down.
TEST_CASE("SynScan Link - a Connect after a Disconnect of a lost link opens a session without a teardown",
          "[synscan][telescope][unit][fake][link-lost]") {
    SerialRig rig;
    ReleasePort release_port{rig.driver()};
    auto& driver = rig.driver();
    connect_serial(rig);
    rig.fake().handset->unplug();
    require_alpaca_error([&] { driver.set_tracking(false); }, err::NotConnected);
    check_lost(driver);
    driver.set_connected(false);
    rig.fake().replug();

    std::atomic<int> teardowns{0};
    sc::set_closing_hook_for_testing(driver, [&] { ++teardowns; });
    driver.set_connected(true);
    sc::set_closing_hook_for_testing(driver, {});
    CHECK(driver.get_connected());
    CHECK(teardowns.load() == 0);
}

TEST_CASE("SynScan Link - a write to a pulled mount loses the link at once and Disconnect clears the reason",
          "[synscan][telescope][unit][fake][link-lost]") {
    SerialRig rig;
    ReleasePort release_port{rig.driver()};
    auto& driver = rig.driver();
    connect_serial(rig);
    rig.fake().handset->unplug();  // idle: the next command's write meets the dead port (EIO)

    SECTION("a command that waits for its reply") {
        require_alpaca_error([&] { driver.set_tracking(false); }, err::NotConnected);
    }
    SECTION("a fire-and-forget command") {
        driver.set_allow_raw_motion_commands(true);  // #2818: M is a motion command, refused without the override
        require_alpaca_error([&] { (void)driver.command_blind("M", true); }, err::NotConnected);
    }
    check_lost(driver);
    CHECK(driver.get_link_fault().find("serial link lost (write)") != std::string::npos);
    driver.set_connected(false);
    CHECK(driver.get_link_fault().empty());
}

// Issue #2262: EBADF on the mount's own serial fd is a lost link, as on every serial vendor (the shared
// util::SerialLink verdict). Before #2262 the wrapper said "EBADF is not one": the write failed with DriverException
// and Connected kept reading true over a dead fd.
TEST_CASE("SynScan Link - EBADF on a command write loses the link at once",
          "[synscan][telescope][unit][fake][link-lost][issue2262]") {
    SerialRig rig;
    ReleasePort release_port{rig.driver()};
    auto& driver = rig.driver();
    const std::string pts = rig.fake().handset->slave_path();
    const auto before = alpacacore::test::fds_open_on(pts);
    connect_serial(rig);  // the poll is parked: only the case's own call reaches the fd
    const int fd = alpacacore::test::new_fd(before, alpacacore::test::fds_open_on(pts));
    REQUIRE(fd >= 0);
    REQUIRE(alpacacore::test::make_fd_unwritable(fd));

    require_alpaca_error([&] { driver.set_tracking(false); }, err::NotConnected);
    check_lost(driver);
    CHECK(driver.get_link_fault().find("serial link lost (write): " + alpacacore::util::errno_string(EBADF)) !=
          std::string::npos);
    driver.set_connected(false);
    CHECK(driver.get_link_fault().empty());
}

// A write that fails for a reason that is not a lost link (a full device, ENOSPC) fails the command and keeps the port.
TEST_CASE("SynScan Link - a command write that fails with ENOSPC fails the command and keeps the link",
          "[synscan][telescope][unit][fake][link-lost]") {
    SerialRig rig;
    ReleasePort release_port{rig.driver()};
    auto& driver = rig.driver();
    const std::string pts = rig.fake().handset->slave_path();
    const auto before = alpacacore::test::fds_open_on(pts);
    connect_serial(rig);
    const int fd = alpacacore::test::new_fd(before, alpacacore::test::fds_open_on(pts));
    REQUIRE(fd >= 0);
    REQUIRE(alpacacore::test::make_fd_full(fd));

    require_alpaca_error([&] { driver.set_tracking(false); }, err::DriverException);
    CHECK(driver.get_connected());
    CHECK(driver.get_link_fault().find("link lost") == std::string::npos);
}

// The line operators read to see which mount went: it names the TCP endpoint or the serial port.
TEST_CASE("SynScan Link - the link lost log names the TCP endpoint or the serial port",
          "[synscan][telescope][unit][fake][link-lost]") {
    std::mutex mutex;
    std::vector<std::string> lost;
    struct SinkGuard {
        alpacacore::logging::LogSink previous = alpacacore::logging::get_log_sink();
        ~SinkGuard() { alpacacore::logging::set_log_sink(previous); }
    } sink_guard;
    alpacacore::logging::set_log_sink(
        [&](alpacacore::logging::LogLevel level, std::string_view component, std::string_view message) {
            if (level != alpacacore::logging::LogLevel::Error || component != "SynScan") return;
            if (message.rfind("Mount link lost on ", 0) != 0) return;
            std::lock_guard<std::mutex> lock(mutex);
            lost.emplace_back(message);
        });
    const auto logged = [&] {
        std::lock_guard<std::mutex> lock(mutex);
        return lost;
    };

    SECTION("TCP") {
        TcpRig rig(3000);
        auto& driver = rig.driver();
        driver.set_connected(true);
        REQUIRE(driver.get_connected());
        rig.pause(true);
        REQUIRE(rig.fake().server.drop_connections());
        require_alpaca_error([&] { driver.set_tracking(false); }, err::NotConnected);
        const auto lines = logged();
        REQUIRE(lines.size() == 1);
        const std::string where = "127.0.0.1:" + std::to_string(rig.fake().server.port());
        CHECK(lines[0].rfind("Mount link lost on " + where + ": SynScan network link lost", 0) == 0);
        driver.set_connected(false);
    }
    SECTION("serial") {
        SerialRig rig;
        ReleasePort release_port{rig.driver()};
        auto& driver = rig.driver();
        connect_serial(rig);
        rig.fake().handset->unplug();
        require_alpaca_error([&] { driver.set_tracking(false); }, err::NotConnected);
        const auto lines = logged();
        REQUIRE(lines.size() == 1);
        CHECK(lines[0].rfind("Mount link lost on " + rig.fake().port.path.string() + ": SynScan serial link lost", 0) ==
              0);
    }
}

TEST_CASE("SynScan Link - a hangup in a fire-and-forget command's reply drain fails that call and Connect reopens it",
          "[synscan][telescope][unit][fake][link-lost]") {
    SerialRig rig;
    ReleasePort release_port{rig.driver()};
    auto& driver = rig.driver();
    connect_serial(rig);
    rig.fake().handset->unplug_on(on_command('M'));  // the drain after the write hangs up instead of going quiet
    driver.set_allow_raw_motion_commands(true);      // #2818: M is a motion command, refused without the override
    require_alpaca_error([&] { (void)driver.command_blind("M", true); }, err::NotConnected);
    check_lost(driver);
    // The paused poll has not run since, so only the wrapper knows the link is lost: Connect still relinks.
    rig.fake().replug();
    driver.set_connected(true);
    CHECK(driver.get_connected());
}

TEST_CASE("SynScan Link - a cable pulled during the status poll ends the poll in that tick",
          "[synscan][telescope][unit][fake][link-lost]") {
    SerialRig rig;
    ReleasePort release_port{rig.driver()};
    auto& driver = rig.driver();
    connect_serial(rig);
    rig.pause(false);
    SECTION("the position read") { rig.fake().handset->unplug_on(on_command('e')); }
    SECTION("the pier-side read of a full tick, whose failure the sample does without") {
        for (int short_tick = 1; short_tick < 4; ++short_tick) advance_settled(rig, kPollPeriod);
        rig.fake().handset->unplug_on(on_command('p'));  // tick 4 is a full one
    }
    advance_settled(rig, kPollPeriod);
    REQUIRE(rig.fake().handset->unplugged());
    CHECK(rig.clock().waiter_count() == 0);  // the poll body ended in the tick that met the pull
    check_lost(driver);
    CHECK(driver.get_link_fault().find("serial link lost (hangup)") != std::string::npos);
}

TEST_CASE("SynScan Link - a cable pulled during the connect fails the Connect with NotConnected",
          "[synscan][telescope][unit][fake][link-lost]") {
    const bool sync_time = GENERATE(false, true);  // with the time write, set_time() would meet the released port
    CAPTURE(sync_time);
    // The connect writes the time only while the host clock is trusted (open-astro#2419): forced here, so the time
    // write runs on every host, not only an NTP-synchronised one. Declared before the rig, so it outlives the driver.
    struct TrustedHostClock {
        TrustedHostClock() {
            alpacacore::util::HostClockTrust::reset_for_testing();
            alpacacore::util::ClientUtcWarning::set_host_synchronized_probe([] { return true; });
        }
        ~TrustedHostClock() {
            alpacacore::util::ClientUtcWarning::set_host_synchronized_probe(nullptr);
            alpacacore::util::HostClockTrust::reset_for_testing();
        }
        TrustedHostClock(const TrustedHostClock&) = delete;
        TrustedHostClock& operator=(const TrustedHostClock&) = delete;
    } trusted;
    SerialRig rig(sync_time);
    ReleasePort release_port{rig.driver()};
    auto& driver = rig.driver();
    rig.fake().handset->unplug_on(on_command('V'));  // the first handshake query; the connect swallows its failure
    require_alpaca_error([&] { driver.set_connected(true); }, err::NotConnected);
    CHECK_FALSE(driver.get_connected());
    CHECK_FALSE(sc::SynScanProtocolWrapper::instance().is_connected());
    rig.fake().replug();
    driver.set_connected(true);
    CHECK(driver.get_connected());
}

TEST_CASE("SynScan Link - a cable pulled mid-slew loses the link and the slew body ends",
          "[synscan][telescope][unit][fake][link-lost]") {
    SerialRig rig;
    ReleasePort release_port{rig.driver()};
    auto& driver = rig.driver();
    connect_serial(rig);
    const auto idle = rig.clock().waiter_count();  // the paused poll body
    rig.fake().handset->unplug_on(after_goto());
    driver.slew_to_coordinates_async(5.5, 20.0);
    // The body's first status read after the GOTO meets the pull: it reads the handset inside the forced-Slewing
    // window too, for the start grace (#2412).
    // Real time bounds the wait: the body runs on its own thread, so steps alone could pass before it even sends.
    const auto deadline = std::chrono::steady_clock::now() + seconds(10);
    while ((!rig.fake().handset->unplugged() || driver.get_connected() || rig.clock().waiter_count() > idle) &&
           std::chrono::steady_clock::now() < deadline) {
        advance_settled(rig, milliseconds(250));
        std::this_thread::sleep_for(milliseconds(10));
    }
    REQUIRE(rig.fake().handset->unplugged());
    check_lost(driver);
    CHECK(rig.clock().waiter_count() == idle);  // the body ended on its connection check
}

TEST_CASE("SynScan Link - a cable pulled mid-park loses the link and the park body ends on its own",
          "[synscan][telescope][unit][fake][link-lost]") {
    SerialRig rig;
    ReleasePort release_port{rig.driver()};
    auto& driver = rig.driver();
    connect_serial(rig);
    const auto idle = rig.clock().waiter_count();
    rig.fake().handset->unplug_on(after_goto());
    driver.park();
    REQUIRE(rig.clock().wait_for_waiters(idle + 1, kSettle));
    advance_settled(rig, milliseconds(8250));  // past the park's forced-Slewing window: it reads the handset
    REQUIRE(rig.fake().handset->unplugged());
    check_lost(driver);
    // Each further completion read fails at once on the released port; the third in a row ends the body.
    for (int i = 0; i < 4 && rig.clock().waiter_count() > idle; ++i) advance_settled(rig, milliseconds(250));
    CHECK(rig.clock().waiter_count() == idle);
    CHECK_FALSE(driver.get_connected());
}

TEST_CASE("SynScan Link - a cable pulled at a pulse's end loses the link and the pulse body ends",
          "[synscan][telescope][unit][fake][link-lost]") {
    SerialRig rig;
    ReleasePort release_port{rig.driver()};
    auto& driver = rig.driver();
    connect_serial(rig);
    const auto idle = rig.clock().waiter_count();
    rig.fake().handset->unplug_on(on_command('T'));  // an RA pulse on a tracking mount ends with the tracking write
    driver.pulse_guide(2, 5000);
    REQUIRE(rig.clock().wait_for_waiters(idle + 1, kSettle));
    advance_settled(rig, milliseconds(5000));
    REQUIRE(rig.fake().handset->unplugged());
    check_lost(driver);
    require_alpaca_error([&] { (void)driver.get_is_pulse_guiding(); }, err::NotConnected);
    // The two retries fail at once on the released port, 100 ms apart; then the body ends.
    for (int i = 0; i < 4 && rig.clock().waiter_count() > idle; ++i) advance_settled(rig, milliseconds(100));
    CHECK(rig.clock().waiter_count() == idle);
}

// A Tracking write queued behind the exchange that meets the pull: its turn comes after the wrapper has latched the
// loss and disconnected, so it must read NotConnected, not send and surface the wrapper's "Not connected" as a
// DriverException. No sleeps: the holder's pull waits on a latch until the second writer reports (the wire-turn seam)
// that it has taken its ticket.
TEST_CASE("SynScan Link - a Tracking write waiting its turn when the cable is pulled gets NotConnected",
          "[synscan][telescope][unit][fake][link-lost]") {
    SerialRig rig;
    ReleasePort release_port{rig.driver()};
    auto& driver = rig.driver();
    connect_serial(rig);

    std::promise<void> on_wire;
    std::promise<void> release;
    auto release_future = release.get_future().share();
    auto fired = std::make_shared<std::atomic<bool>>(false);
    rig.fake().handset->unplug_on([&on_wire, release_future, fired](const std::string& chunk) {
        if (chunk.empty() || chunk[0] != 'T' || fired->exchange(true)) return false;
        on_wire.set_value();  // the holder's tracking write is on the wire
        release_future.wait();
        return true;
    });

    std::promise<void> queued;
    std::atomic<bool> queued_set{false};
    std::atomic<int> holder_code{-1};
    std::atomic<int> waiter_code{-1};
    const auto run = [&](std::atomic<int>& code) {
        try {
            driver.set_tracking(false);
            code = 0;
        } catch (const alpacacore::AlpacaException& e) {
            code = e.error_code();
        }
    };
    std::thread holder([&] { run(holder_code); });
    std::thread waiter;
    // A failed REQUIRE unwinds the case: free the latch and join, so no joinable thread reaches std::terminate.
    struct Cleanup {
        std::promise<void>& release;
        std::atomic<bool>& released;
        std::thread& holder;
        std::thread& waiter;
        ~Cleanup() {
            if (!released.exchange(true)) release.set_value();
            if (holder.joinable()) holder.join();
            if (waiter.joinable()) waiter.join();
        }
    };
    std::atomic<bool> released{false};
    Cleanup cleanup{release, released, holder, waiter};

    REQUIRE(on_wire.get_future().wait_for(kSettle) == std::future_status::ready);
    sc::set_wire_turn_wait_hook_for_testing(rig.driver(), [&] {
        if (!queued_set.exchange(true)) queued.set_value();
    });
    waiter = std::thread([&] { run(waiter_code); });
    REQUIRE(queued.get_future().wait_for(kSettle) == std::future_status::ready);
    sc::set_wire_turn_wait_hook_for_testing(rig.driver(), nullptr);

    released = true;
    release.set_value();
    holder.join();
    waiter.join();
    REQUIRE(rig.fake().handset->unplugged());
    CHECK(holder_code == err::NotConnected);
    CHECK(waiter_code == err::NotConnected);
    CHECK_FALSE(driver.get_connected());
}

// Over TCP (SynScan Wi-Fi) a peer hangup is positive evidence that the transport is gone, as a pulled cable is over
// serial (decision 0009 rule 2a, #2718): the exchange in flight answers NotConnected and Connected reads false at once.
// Falsified by: synscan_protocol_wrapper.cpp throw_link_lost() failing the link over serial only (the exchange answers
// DriverException and Connected stays true)
TEST_CASE("SynScan Link - over TCP a hangup is a lost link at once", "[synscan][telescope][unit][fake][link-lost]") {
    TcpRig rig(3000);
    const auto& st = rig.fake().st;
    auto* const driver = &rig.driver();
    REQUIRE(rig.fake().server.ok());
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    rig.pause(true);

    st->mute = true;
    const int before = st->transactions.load();
    int code = 0;
    std::thread call([&] {
        try {
            driver->set_tracking(false);
        } catch (const alpacacore::AlpacaException& e) {
            code = e.error_code();
        }
    });
    // A failed REQUIRE below unwinds the case; joining here keeps a joinable thread from reaching std::terminate.
    struct JoinOnExit {
        std::thread& t;
        ~JoinOnExit() {
            if (t.joinable()) t.join();
        }
    } join_call{call};
    const auto deadline = std::chrono::steady_clock::now() + seconds(2);
    while (st->transactions.load() == before && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(milliseconds(5));
    }
    REQUIRE(st->transactions.load() > before);
    REQUIRE(rig.fake().server.drop_connections());  // the read in flight meets the reset
    call.join();
    CHECK(code == err::NotConnected);
    CHECK_FALSE(driver->get_connected());
    CHECK_FALSE(driver->get_link_fault().empty());
    driver->set_connected(false);
}

// #2412 (#2396 AB-9): motion running when the link dropped is stopped by the next Connect, with AbortSlew's stops
// right after the echo test and before the handshake's first query, never forgotten.
namespace {

// The first `M` (cancel GOTO) the handset received after the echo, and before the version query `V`.
bool relink_stops_first(const std::string& received) {
    const auto stop = received.find('M');
    const auto version = received.find('V');
    return !received.empty() && received[0] == 'K' && stop != std::string::npos &&
           (version == std::string::npos || stop < version) && received.find('P', stop) != std::string::npos;
}

}  // namespace

TEST_CASE("SynScan Link - a MoveAxis running when the cable is pulled is stopped by the next Connect",
          "[synscan][telescope][unit][fake][link-lost][goto-safety]") {
    SerialRig rig;
    ReleasePort release_port{rig.driver()};
    auto& driver = rig.driver();
    connect_serial(rig);
    REQUIRE_NOTHROW(driver.move_axis(0, 1.0));
    rig.fake().handset->unplug();
    require_alpaca_error([&] { driver.set_tracking(false); }, err::NotConnected);
    check_lost(driver);

    rig.fake().replug();
    alpacacore::test::call_stepping(rig.clock(), [&] { driver.set_connected(true); });  // the relink stop is verified
    REQUIRE(driver.get_connected());
    const std::string received = rig.fake().handset->received();
    CHECK(relink_stops_first(received));
    // The RA stop also stops tracking: the mode cached at the record (1) goes back before the handshake's `V`.
    const auto stop = received.find('M');
    const auto restore = received.find(std::string("T\x01", 2), stop == std::string::npos ? 0 : stop);
    CHECK(restore != std::string::npos);
    CHECK(restore < received.find('V'));
}

TEST_CASE("SynScan Link - a bound stop the link loss refused is sent by the next Connect",
          "[synscan][telescope][unit][fake][link-lost][goto-safety]") {
    SerialRig rig;
    ReleasePort release_port{rig.driver()};
    auto& driver = rig.driver();
    connect_serial(rig);
    REQUIRE_NOTHROW(driver.move_axis(1, 1.0));
    REQUIRE(rig.clock().wait_for_waiters(2, kSettle));  // the paused poll and the MoveAxis cap
    rig.fake().handset->unplug_on(on_command('P'));     // the cap's stop meets the pulled cable
    advance_settled(rig, seconds(61));
    CHECK(rig.fake().handset->unplugged());
    rig.fake().replug();
    alpacacore::test::call_stepping(rig.clock(), [&] { driver.set_connected(true); });  // the relink stop is verified
    REQUIRE(driver.get_connected());
    CHECK(relink_stops_first(rig.fake().handset->received()));
}

TEST_CASE("SynScan Link - a Connect after a clean Disconnect sends no relink stop",
          "[synscan][telescope][unit][fake][link-lost][goto-safety]") {
    SerialRig rig;
    ReleasePort release_port{rig.driver()};
    auto& driver = rig.driver();
    connect_serial(rig);
    REQUIRE_NOTHROW(driver.move_axis(0, 1.0));
    driver.set_connected(false);  // a live link: the Disconnect itself stopped the move (#3904)
    // The RA stop also stops tracking, so the mode goes back after it, as MoveAxis(0, 0) sends it.
    REQUIRE(alpacacore::test::wait_until([&] {
        const std::string sent = rig.fake().handset->received();
        const auto stop = sent.find(std::string("P\x03\x10\x06\0\0\0\0", 8));
        return stop != std::string::npos && sent.find(std::string("T\x01", 2), stop) != std::string::npos;
    }));
    rig.fake().replug();
    driver.set_connected(true);
    REQUIRE(driver.get_connected());
    CHECK_FALSE(relink_stops_first(rig.fake().handset->received()));
}

TEST_CASE("SynScan Link - a relink stop that went out is not owed again by the next Connect",
          "[synscan][telescope][unit][fake][link-lost][goto-safety]") {
    SerialRig rig;
    ReleasePort release_port{rig.driver()};
    auto& driver = rig.driver();
    connect_serial(rig);
    REQUIRE_NOTHROW(driver.move_axis(0, 1.0));
    rig.fake().handset->unplug();
    require_alpaca_error([&] { driver.set_tracking(false); }, err::NotConnected);
    rig.fake().replug();
    alpacacore::test::call_stepping(rig.clock(), [&] { driver.set_connected(true); });  // the relink stop is verified
    REQUIRE(driver.get_connected());
    REQUIRE(relink_stops_first(rig.fake().handset->received()));

    driver.set_connected(false);
    rig.fake().replug();
    alpacacore::test::call_stepping(rig.clock(), [&] { driver.set_connected(true); });
    REQUIRE(driver.get_connected());
    CHECK_FALSE(relink_stops_first(rig.fake().handset->received()));
}

TEST_CASE("SynScan Link - a Disconnect over a lost link keeps the relink stop for the next Connect",
          "[synscan][telescope][unit][fake][link-lost][goto-safety]") {
    SerialRig rig;
    ReleasePort release_port{rig.driver()};
    auto& driver = rig.driver();
    connect_serial(rig);
    REQUIRE_NOTHROW(driver.move_axis(0, 1.0));
    rig.fake().handset->unplug();
    require_alpaca_error([&] { driver.set_tracking(false); }, err::NotConnected);
    driver.set_connected(false);  // the client disconnects first
    rig.fake().replug();
    alpacacore::test::call_stepping(rig.clock(), [&] { driver.set_connected(true); });  // the relink stop is verified
    REQUIRE(driver.get_connected());
    CHECK(relink_stops_first(rig.fake().handset->received()));
}

// #3906: two entries of one brand on the process-wide wrapper, one of which lost its link (lost_mount_entry_cases.h).
namespace {

using alpacacore::test::lost_entry::Leave;

sc::ConnectionInfo network_endpoint(int port) {
    sc::ConnectionInfo info;
    info.type = sc::ConnectionType::Network;
    info.host = "127.0.0.1";
    info.tcp_port = port;
    return info;
}

const alpacacore::test::lost_entry::Vendor& synscan_entries() {
    static const alpacacore::test::lost_entry::Vendor vendor{
        [] {
            auto state = std::make_shared<Handset>();
            return alpacacore::test::lost_entry::recording_mount(
                [state](const std::string& command) { return reply(*state, command); });
        },
        [](int device_number, int port, alpacacore::util::TaskClock& clock) {
            return sc::create_synscan_telescope_with_site(device_number, network_endpoint(port), sc::SynScanVersion::V4,
                                                          -33.856784, 151.215297, 42.0, false,
                                                          sc::SynScanAlignmentSetting::Auto, clock);
        },
        sc::set_status_poll_paused_for_testing,
        1,
        1.0,
        "V",
        "r",
        [](const std::vector<std::string>& session) {
            std::string received;
            for (const auto& command : session) received += command;
            return relink_stops_first(received);
        }};
    return vendor;
}

}  // namespace

TEST_CASE("SynScan second entry - an entry that lost its link leaves the mount connected since alone (#3906)",
          "[synscan][telescope][unit][fake][link-lost][goto-safety][second-entry]") {
    const auto motion = GENERATE(alpacacore::test::lost_entry::Motion::Jog, alpacacore::test::lost_entry::Motion::Goto);
    const auto leave = GENERATE(Leave::Stays, Leave::Disconnect, Leave::Removal);
    CAPTURE(static_cast<int>(motion), static_cast<int>(leave));
    alpacacore::test::lost_entry::leaves_the_other_mount_alone(synscan_entries(), motion, leave);
}

TEST_CASE("SynScan second entry - the stop owed by a lost entry goes out at its own next Connect (#3906)",
          "[synscan][telescope][unit][fake][link-lost][goto-safety][second-entry]") {
    const auto motion = GENERATE(alpacacore::test::lost_entry::Motion::Jog, alpacacore::test::lost_entry::Motion::Goto);
    const auto leave = GENERATE(Leave::Stays, Leave::Disconnect);
    CAPTURE(static_cast<int>(motion), static_cast<int>(leave));
    alpacacore::test::lost_entry::keeps_the_owed_stop(synscan_entries(), motion, leave);
}

TEST_CASE("SynScan second entry - a Connect of the entry that lost its link takes the link (#3906)",
          "[synscan][telescope][unit][fake][link-lost][second-entry]") {
    alpacacore::test::lost_entry::a_connect_takes_the_link(synscan_entries());
}

TEST_CASE("SynScan second entry - a Connect that lost its own link leaves the entry connected since alone (#3906)",
          "[synscan][telescope][unit][fake][link-lost][second-entry]") {
    alpacacore::test::lost_entry::a_connect_that_lost_its_link_closes_no_other(synscan_entries(),
                                                                               "Configured site was not written");
}

TEST_CASE("SynScan second entry - a refused Connect closes the link of the connected entry (#3906)",
          "[synscan][telescope][unit][fake][second-entry]") {
    alpacacore::test::lost_entry::a_refused_connect_closes_the_link(synscan_entries(),
                                                                    "Only one SynScan mount per bridge");
}

// The interrupt that ends a read in flight (#2070) is the wrapper's, which both entries share. The other entry's
// handset answers 300 ms after the teardown has raised its interrupt, several read slices later.
TEST_CASE("SynScan second entry - the teardown of a lost entry does not cut the other entry's exchange (#3906)",
          "[synscan][telescope][unit][fake][link-lost][second-entry]") {
    const auto leave = GENERATE(Leave::Disconnect, Leave::Removal);
    CAPTURE(static_cast<int>(leave));
    alpacacore::test::lost_entry::Entry lost(synscan_entries(), 0);
    lost.connect();
    lost.lose_link_during(alpacacore::test::lost_entry::Motion::Jog);

    std::promise<void> asked;
    std::promise<void> answer;
    const auto may_answer = answer.get_future().share();
    const auto live_mount = alpacacore::test::lost_entry::recording_mount([&](const std::string& command) {
        if (command != "L") return std::string("#");
        asked.set_value();
        may_answer.wait();
        return std::string("0#");
    });
    sc::SynScanProtocolWrapper live;
    REQUIRE(live.connect(network_endpoint(live_mount.port)));
    std::atomic<int> code{-1};
    std::thread exchange([&] { code = alpacacore::test::worker_code_of([&] { (void)live.is_goto_in_progress(); }); });
    const bool in_flight = asked.get_future().wait_for(kSettle) == std::future_status::ready;
    std::atomic<bool> answered{false};
    sc::set_closing_hook_for_testing(*lost.driver, [&] {
        if (answered.exchange(true)) return;  // a removal tears down twice
        std::this_thread::sleep_for(milliseconds(300));
        answer.set_value();
    });
    if (leave == Leave::Disconnect) lost.driver->set_connected(false);
    if (leave == Leave::Removal) lost.driver.reset();
    if (!answered.exchange(true)) answer.set_value();
    exchange.join();
    CHECK(in_flight);
    CHECK(code == 0);
    CHECK(live.is_connected());
    live.disconnect();
}

// SiderealTime answers without a connection, so an entry that is not connected must not take the other entry's Connect
// for a loss of its own link.
TEST_CASE("SynScan second entry - SiderealTime of a disconnected entry answers while another is connected (#3906)",
          "[synscan][telescope][unit][fake][second-entry]") {
    alpacacore::test::lost_entry::Entry first(synscan_entries(), 0);
    const bool connected_before = GENERATE(false, true);
    CAPTURE(connected_before);
    if (connected_before) {
        first.connect();
        first.driver->set_connected(false);
    }
    CHECK_NOTHROW((void)first.driver->get_sidereal_time());
    alpacacore::test::lost_entry::Entry second(synscan_entries(), 1);
    second.connect();
    CHECK_NOTHROW((void)first.driver->get_sidereal_time());
}

TEST_CASE("SynScan wrapper - an object whose session another one replaced does not reach the mount (#3906)",
          "[synscan][telescope][unit][fake][link-lost][second-entry]") {
    const auto lost_mount = synscan_entries().mount();
    const auto live_mount = alpacacore::test::lost_entry::recording_mount(
        [](const std::string& command) { return std::string(command == "V" ? "042A00#" : ""); });
    sc::SynScanProtocolWrapper lost;
    sc::SynScanProtocolWrapper live;
    REQUIRE(lost.connect(network_endpoint(lost_mount.port)));
    REQUIRE_NOTHROW((void)lost.send_command("V"));  // so that the fake has accepted the connection it drops
    lost_mount.drop();
    require_alpaca_error([&] { (void)lost.send_command("V"); }, err::NotConnected);
    const std::string reason = lost.link_fault();
    CHECK_FALSE(reason.empty());
    REQUIRE(live.connect(network_endpoint(live_mount.port)));

    CHECK_FALSE(lost.link_alive());
    CHECK(lost.link_fault() == reason);
    require_alpaca_error([&] { (void)lost.send_command("V"); }, err::NotConnected);
    require_alpaca_error([&] { lost.send_command_blind("M"); }, err::NotConnected);
    require_alpaca_error([&] { lost.stop_axes_before_close(true, true, 1, seconds(1)); }, err::NotConnected);
    lost.disconnect();
    CHECK(live_mount.commands().empty());
    CHECK(live.is_connected());
    CHECK(live.link_alive());
    CHECK(live.link_fault().empty());

    lost.set_interrupt(true);
    CHECK_NOTHROW((void)live.send_command("V"));
    live.set_interrupt(true);
    lost.set_interrupt(false);  // nor does it end the interrupt that the session's own Disconnect raised
    require_alpaca_error([&] { (void)live.send_command("L"); }, err::NotConnected);  // which gets no reply
    live.set_interrupt(false);
    live.disconnect();
    CHECK_FALSE(live.is_connected());
}

// The SynScan handset has no home command (CanFindHome is false).
TEST_CASE("SynScan findhomeissensorsearch is false", "[synscan][telescope][findhome-sensor]") {
    TcpRig rig;
    REQUIRE(rig.fake().server.ok());
    REQUIRE(rig.connect());
    auto* const driver = &rig.driver();
    REQUIRE(driver->get_connected());
    const auto actions = driver->get_supported_actions();
    CHECK(std::find(actions.begin(), actions.end(), "findhomeissensorsearch") != actions.end());
    CHECK(driver->can_action("findhomeissensorsearch"));
    CHECK(driver->action("findhomeissensorsearch", "") ==
          "{\"sensor_search\":false,\"method\":\"not_supported\",\"model\":\"\"}");
    driver->set_connected(false);
    CHECK_FALSE(driver->can_action("findhomeissensorsearch"));
    require_alpaca_error([&] { (void)driver->action("findhomeissensorsearch", ""); },
                         alpacacore::AlpacaError::NotConnected);
}

TEST_CASE("SynScan findhomeissensorsearch - an unknown action name is not an action while connected",
          "[synscan][telescope][findhome-sensor]") {
    TcpRig rig;
    REQUIRE(rig.fake().server.ok());
    REQUIRE(rig.connect());
    auto* const driver = &rig.driver();
    CHECK_FALSE(driver->can_action("no-such-action"));
    CHECK_FALSE(driver->can_action(""));
    driver->set_connected(false);
}

// #2412 (#2652 review): the relink stop is verified like AbortSlew's: a mount still moving after 3 stops fails the
// Connect, and the record stays for the next one.
TEST_CASE("SynScan Link - a relink stop the mount ignores fails the Connect after 3 stops",
          "[synscan][telescope][unit][fake][link-lost][goto-safety]") {
    SerialRig rig;
    ReleasePort release_port{rig.driver()};
    auto& driver = rig.driver();
    connect_serial(rig);
    REQUIRE_NOTHROW(driver.move_axis(0, 1.0));
    rig.fake().handset->unplug();
    require_alpaca_error([&] { driver.set_tracking(false); }, err::NotConnected);
    rig.fake().st->ra_drift.store(1000);  // about 77 arcsec per read: never still
    rig.fake().replug();
    std::string thrown;
    try {
        alpacacore::test::call_stepping(rig.clock(), [&] { driver.set_connected(true); });
    } catch (const alpacacore::AlpacaException& ex) {
        thrown = ex.what();
    }
    CHECK(thrown.find("AbortSlew: the mount still reports motion after 3 stops") != std::string::npos);
    CHECK_FALSE(driver.get_connected());
    const std::string received = rig.fake().handset->received();
    CHECK(std::count(received.begin(), received.end(), 'M') == 3);
    // The record stays: a later Connect to a mount that is still sends the stops first again.
    rig.fake().st->ra_drift.store(0);
    rig.fake().replug();
    alpacacore::test::call_stepping(rig.clock(), [&] { driver.set_connected(true); });
    REQUIRE(driver.get_connected());
    CHECK(relink_stops_first(rig.fake().handset->received()));
}

// #2652 review: a disconnect during AbortSlew's verified stop keeps the 5 s bound. The verify stops at its next
// exchange boundary once closing_ is set, as the poll and the hunt do, so the disconnect waits for the stops' own
// replies (at most the documented 4 at 1.2 s), not for the verify's rounds of reads and resends.
TEST_CASE("SynScan snapshot - set_connected(false) returns within 5 s while AbortSlew verifies its stop",
          "[synscan][telescope][snapshot][connect][goto-safety]") {
    TcpRig rig(3000);  // a response timeout above the injected latency, so a slow reply is an answer
    const auto& st = rig.fake().st;
    auto* const driver = &rig.driver();
    REQUIRE(rig.fake().server.ok());
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    rig.pause(true);
    REQUIRE(rig.clock().wait_for_waiters(1, kSettle));
    st->slewing = true;
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(2.0, 30.0));

    // AbortSlew returns once its stops are sent (#3202); the verify runs on the slew slot. Slow the replies down
    // now, so the verify runs on a slow link while the disconnect waits.
    REQUIRE_NOTHROW(driver->abort_slew());
    REQUIRE(st->m_count.load() > 0);
    std::atomic<bool> disconnected{false};
    std::thread stepper([&] {
        while (!disconnected.load()) {
            rig.clock().advance(milliseconds(50));
            rig.clock().wait_for_woken_settled(milliseconds(100));
            std::this_thread::sleep_for(milliseconds(1));
        }
    });
    st->latency_ms = 1200;
    const bool stopping = driver->get_slewing();  // the stop is not verified yet: the handset still slews
    const auto elapsed = timed([&] { driver->set_connected(false); });
    disconnected = true;
    st->latency_ms = 0;
    stepper.join();
    REQUIRE(stopping);
    CHECK(elapsed < seconds(5));
}

// #2858: a read sent through CommandBlind or CommandBool is answered on its own exchange, so a reply that comes after
// the 40 ms blind drain never answers the next command.
TEST_CASE("SynScan raw commands - CommandBlind of a read waits for its reply (#2858)",
          "[synscan][telescope][unit][fake][goto-safety]") {
    SerialRig rig;
    ReleasePort release_port{rig.driver()};
    auto& driver = rig.driver();
    connect_serial(rig);
    rig.fake().st->w_latency_ms = 400;
    CHECK(driver.command_blind("w", true).empty());
    CHECK(driver.command_string("V", true) == "042A00");
}

TEST_CASE("SynScan raw commands - CommandBool with raw=false returns the reply (#2858)",
          "[synscan][telescope][unit][fake][goto-safety]") {
    SerialRig rig;
    ReleasePort release_port{rig.driver()};
    auto& driver = rig.driver();
    connect_serial(rig);
    const int l_before = rig.fake().st->l_count.load();
    CHECK_FALSE(driver.command_bool("L", false));  // "0#": no GOTO
    CHECK(rig.fake().st->l_count.load() == l_before + 1);
    CHECK_FALSE(driver.command_bool("L", true));
}

TEST_CASE("SynScan raw commands - CommandBool returns true for a reply of 1 (#2858)",
          "[synscan][telescope][unit][fake][goto-safety]") {
    SerialRig rig;
    ReleasePort release_port{rig.driver()};
    auto& driver = rig.driver();
    connect_serial(rig);
    rig.fake().st->slewing = true;  // `L` answers "1#": a GOTO in progress
    CHECK(driver.command_bool("L", false));
    CHECK(driver.command_bool("L", true));
}

// ── Issue #2819: the read-only motionsafety Action ───────────────────────────────────────────────────────────
//
// Ara and the guider run automated polar alignment only on a driver that lists motionsafety. The reply comes from
// state the driver already holds, so the mount sees nothing: its command ledger is the same before and after.
TEST_CASE("SynScan motionsafety reports its v1 payload and sends nothing", "[synscan][telescope][goto-safety]") {
    TcpRig rig;
    REQUIRE(rig.fake().server.ok());
    REQUIRE(rig.connect());  // the poll is parked: only the case talks
    auto* const driver = &rig.driver();
    const auto actions = driver->get_supported_actions();
    CHECK(std::find(actions.begin(), actions.end(), "motionsafety") != actions.end());
    CHECK(driver->can_action("MotionSafety"));  // action names are case-insensitive
    const auto sent = rig.fake().st->transactions.load();
    const std::string expected =
        "{\"version\":1,\"refusal_reaim\":false,\"raw_motion_filter\":true,\"pier_side_source\":\"ha_model\","
        "\"driver_limits\":false}";
    CHECK(driver->action("motionsafety", "") == expected);
    CHECK(driver->action("MotionSafety", "") == expected);
    CHECK(rig.fake().st->transactions.load() == sent);
    driver->set_connected(false);
    CHECK_FALSE(driver->can_action("motionsafety"));
    alpacacore::test::require_alpaca_error([&] { (void)driver->action("motionsafety", ""); },
                                           alpacacore::AlpacaError::NotConnected);
}

TEST_CASE("SynScan motionsafety reports no raw motion filter while raw motion commands are allowed",
          "[synscan][telescope][goto-safety]") {
    TcpRig rig;
    REQUIRE(rig.fake().server.ok());
    REQUIRE(rig.connect());  // the poll is parked: only the case talks
    auto* const driver = &rig.driver();
    driver->set_allow_raw_motion_commands(true);
    const auto sent = rig.fake().st->transactions.load();
    CHECK(driver->action("motionsafety", "") ==
          "{\"version\":1,\"refusal_reaim\":false,\"raw_motion_filter\":false,\"pier_side_source\":\"ha_model\","
          "\"driver_limits\":false}");
    CHECK(rig.fake().st->transactions.load() == sent);
    driver->set_connected(false);
}
