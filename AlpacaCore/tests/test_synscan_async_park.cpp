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
//
// Park is an asynchronous initiator (issue #208): it must return well inside
// the ConformU 4.5 STANDARD 1 s target while the park slew runs in the
// background, Slewing stays true until the mount arrives, and AtPark flips
// true in the same step Slewing drops. A FakeMountServer plays a SynScan
// handset whose GOTO takes ~1.5 s, so the whole lifecycle runs hardware-free.

#include <alpacacore/telescope_driver.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/link_health.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/util/pointing.h>
#include <alpacacore/vendor/synscan/synscan_protocol_wrapper.h>
#include <alpacacore/vendor/synscan/synscan_telescope_driver.h>

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <future>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <utility>
#include <vector>

#include "catch2_compat.h"
#include "concurrency_stress.h"
#include "driver_rig.h"
#include "fake_mount_server.h"
#include "fake_synscan_handset.h"
#include "fake_task_clock.h"
#include "send_fault_guard.h"

namespace {

using Clock = std::chrono::steady_clock;

using alpacacore::test::FakeSynScanHandset;
using alpacacore::test::SynScanGotoLanding;
using alpacacore::test::wait_until;
using namespace std::chrono_literals;

// This file's handset: a GOTO lands on its aim, and the mount starts at RA 0, Dec 0.
std::shared_ptr<FakeSynScanHandset> make_handset(
    alpacacore::util::TaskClock& clock = alpacacore::util::default_task_clock()) {
    return std::make_shared<FakeSynScanHandset>(clock, SynScanGotoLanding::OnTarget, "00000000,00000000#");
}

alpacacore::vendor::synscan::ConnectionInfo endpoint(int port) {
    alpacacore::vendor::synscan::ConnectionInfo info;
    info.type = alpacacore::vendor::synscan::ConnectionType::Network;
    info.host = "127.0.0.1";
    info.tcp_port = port;
    info.response_timeout_ms = 200;
    return info;
}

// RA in hours of a SynScan GOTO command: "r%08X,%08X" (precise) or "R%04X,%04X".
double goto_ra_hours(const std::string& cmd) {
    const bool precise = cmd.front() == 'r';
    const std::string ra_hex = cmd.substr(1, precise ? 8 : 4);
    const double full_scale = precise ? 4294967296.0 : 65536.0;
    return static_cast<double>(std::stoul(ra_hex, nullptr, 16)) / full_scale * 24.0;
}

// SetPark saves an hour angle against the sidereal clock's LST and Park converts
// it back against the same LST. The callers pin that clock through
// set_sidereal_wall_clock_for_testing(), so after a six-hour shift the RA target
// is 6 h to within one count of the command's resolution (24 bits for "r", 16
// for "R"). An unpinned host clock drifted it by a real second (r4000C300) when
// the two calls straddled a second boundary (#976). Dec is not time-dependent
// and stays exact.
void check_six_hour_park_goto(const std::string& cmd) {
    CHECK(cmd.substr(cmd.find(',')) == (cmd.front() == 'r' ? ",00000000" : ",0000"));
    const double resolution_hours = 24.0 / (cmd.front() == 'r' ? 16777216.0 : 65536.0);
    const double past_six = goto_ra_hours(cmd) - 6.0;
    INFO("RA target past 6 h: " << past_six * 3600.0 << " s");
    CHECK(past_six >= -resolution_hours);
    CHECK(past_six <= resolution_hours);
}

// step_until() with the limit as a step count.
bool advance_until(alpacacore::test::FakeTaskClock& clock, const std::function<bool()>& pred,
                   std::chrono::milliseconds step = std::chrono::milliseconds(250), int max_steps = 200) {
    return alpacacore::test::step_until(clock, pred, {.step = step, .limit = step * max_steps});
}

// Names the Park body's thread through the slew spawn seam, so a stepping loop waits for the body's own wait on the
// clock. The status poll is always parked on the clock, so a waiter count is met while the body is still sending its
// GOTO, and virtual time then runs ahead of the body (#2561, #2811). Declare it before the driver: the driver joins the
// body thread before this goes.
class ParkBodyThread {
public:
    void install(alpacacore::TelescopeDriver& driver) {
        alpacacore::vendor::synscan::seams_for_testing(driver).slew_spawn.set([this](std::function<void()> body) {
            // After freeze() a later body (AbortSlew's stop check, #3202) is not the Park body this tracks.
            if (frozen_.load()) return std::thread(std::move(body));
            ended_.store(false);
            std::thread thread([this, body = std::move(body)] {
                body();
                ended_.store(true);
            });
            id_.store(thread.get_id());
            return thread;
        });
    }

    // Whether the body is parked on the clock, or has ended, within 5 s of real time.
    bool parked(alpacacore::test::FakeTaskClock& clock) const {
        return ended_.load() || clock.wait_for_waiter_thread(id_.load(), std::chrono::seconds(5));
    }

    // A paused status poll still waits on the clock. Step only while Park itself is waiting, so a real socket
    // timeout does not advance the mount's virtual time or age its last status frame.
    bool finish(alpacacore::test::FakeTaskClock& clock) const {
        return wait_until([&] {
            if (clock.wait_for_waiter_thread(id_.load(), 10ms)) {
                clock.advance(100ms);
                clock.wait_for_woken_settled(100ms);
            }
            return ended_.load();
        });
    }

    // Stops tracking later bodies: the one spawned so far stays the Park body.
    void freeze() { frozen_.store(true); }

    bool on_body_thread() const { return std::this_thread::get_id() == id_.load(); }

private:
    std::atomic<std::thread::id> id_{};
    std::atomic<bool> ended_{false};
    std::atomic<bool> frozen_{false};
};

}  // namespace

TEST_CASE("SynScan - get_connected() answers at once while a connect is in flight", "[synscan][telescope][async]") {
    // set_connected(true) holds the driver mutex across every handshake round
    // trip, and the router polls get_connected() throughout (the PUT connected
    // wait, every GET connected). With a mutex-taking getter those calls
    // blocked for the whole connect and the router's deadline never fired
    // (issue #130). Stall the firmware query so the mutex is held for a while
    // and prove the getter still returns immediately.
    static constexpr int kStallMs = 400;  // static: odr-used inside the lambda below
    alpacacore::test::FakeMountServer server([](const std::string& chunk) -> std::string {
        if (chunk.empty()) return "0#";
        switch (chunk[0]) {
            case 'K':  // protocol echo: "K" + byte -> byte + "#"
                return std::string(1, chunk.size() > 1 ? chunk[1] : 'K') + "#";
            case 'V':
                // Real time: the fake mount and the test's own polling run on the host clock, not the driver's task
                // clock.
                std::this_thread::sleep_for(std::chrono::milliseconds(kStallMs));
                return "042A00#";
            case 'e':
            case 'E':
            case 'z':
            case 'Z':
                return "12AB0500,20000500#";
            default:
                return "0#";
        }
    });
    REQUIRE(server.ok());
    auto info = endpoint(server.port());
    info.response_timeout_ms = 1000;  // longer than the stall: the firmware query must succeed, not time out
    auto driver =
        alpacacore::vendor::synscan::create_synscan_telescope(0, info, alpacacore::vendor::synscan::SynScanVersion::V4);

    driver->connect();
    REQUIRE(wait_until([&] { return driver->get_connecting(); }, 1s));
    // Past the port open and the echo, inside the stalled firmware query:
    // the connect task is in the handshake for the next few hundred milliseconds; it holds transition_mutex_ and
    // never mutex_ across an exchange.
    // Real time: the fake mount and the test's own polling run on the host clock, not the driver's task clock.
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    // The flag's value mid-task is driver-specific (SynScan raises it last, after the first frame is held, see
    // .github/instructions/alpaca-http-conformance.instructions.md on why get_connected() is not a completion
    // signal); the contract under test is that the read returns at once while Connecting is still true.
    const auto t0 = Clock::now();
    static_cast<void>(driver->get_connected());
    const auto read_ms = std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now() - t0).count();
    CHECK(read_ms < 100);
    CHECK(driver->get_connecting());

    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    driver->set_connected(false);
}

TEST_CASE("SynScan - a silent handset fails the connect instead of reporting a phantom link",
          "[synscan][telescope][async]") {
    // connect() only opens the port. Before the echo gate a link with nothing
    // listening came up as Connected=true once every handshake query had
    // burnt its full response timeout (all swallowed), and every command then
    // timed out too. Now the echo is the first thing on the wire and its
    // silence fails the connect within a single timeout.
    auto queries = std::make_shared<std::atomic<int>>(0);
    alpacacore::test::FakeMountServer server([queries](const std::string&) -> std::string {
        queries->fetch_add(1);
        return "";  // nothing is ever sent back
    });
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::synscan::create_synscan_telescope(
        0, endpoint(server.port()), alpacacore::vendor::synscan::SynScanVersion::V4);  // 200 ms response timeout

    const auto t0 = Clock::now();
    driver->connect();
    REQUIRE(wait_until([&] { return !driver->get_connecting(); }, 5s));
    const auto connect_ms = std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now() - t0).count();
    CHECK_FALSE(driver->get_connected());
    CHECK(connect_ms < 1000);     // one echo timeout, not five swallowed query timeouts
    CHECK(queries->load() == 1);  // only the echo went out
}

TEST_CASE("SynScan - a garbled echo reply recovers on retry", "[synscan][telescope][async]") {
    // A real handset that answers the echo wrong ONCE (a single garbled
    // byte, not silence and not a different device) must not be treated as
    // "not a handset" - the one retry in echo_test() exists for exactly
    // this case, so a momentary line glitch doesn't fail a real connect.
    auto echo_attempts = std::make_shared<std::atomic<int>>(0);
    alpacacore::test::FakeMountServer server([echo_attempts](const std::string& chunk) -> std::string {
        if (chunk.empty()) return "0#";
        switch (chunk[0]) {
            case 'K': {
                // Only the connect's own echo ('B'): a later query this fake answers too short sends another (#3710).
                if (chunk == "KB" && echo_attempts->fetch_add(1) == 0) {
                    return "X#";  // wrong byte, first attempt only
                }
                return std::string(1, chunk.size() > 1 ? chunk[1] : 'K') + "#";
            }
            case 'V':
                return "042A00#";
            case 'e':
            case 'E':
            case 'z':
            case 'Z':
                return "12AB0500,20000500#";
            default:
                return "0#";
        }
    });
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::synscan::create_synscan_telescope(
        0, endpoint(server.port()), alpacacore::vendor::synscan::SynScanVersion::V4);

    driver->connect();
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    CHECK(echo_attempts->load() == 2);  // one wrong reply, one retry that matched
    driver->set_connected(false);
}

TEST_CASE("SynScan - a stale reply queued ahead of the echo does not fail the connect", "[synscan][telescope][async]") {
    // Right after the port opens, the first '#'-terminated token on the line
    // can be a reply to a command the PREVIOUS session never read (abrupt
    // service restart mid-poll) with the handset's answer to our echo queued
    // right behind it. echo_test() must read past the stale token within its
    // response timeout and accept the echo - not burn its retry on it, and
    // not fail a healthy handset (PR #3 review). Both tokens arrive in one
    // write here, the worst case for a first-token reader.
    auto echo_attempts = std::make_shared<std::atomic<int>>(0);
    alpacacore::test::FakeMountServer server([echo_attempts](const std::string& chunk) -> std::string {
        if (chunk.empty()) return "0#";
        switch (chunk[0]) {
            case 'K':
                if (chunk == "KB") echo_attempts->fetch_add(1);  // the connect's own echo, as above
                return std::string("12AB0500,20000500#") + std::string(1, chunk.size() > 1 ? chunk[1] : 'K') + "#";
            case 'V':
                return "042A00#";
            case 'e':
            case 'E':
            case 'z':
            case 'Z':
                return "12AB0500,20000500#";
            default:
                return "0#";
        }
    });
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::synscan::create_synscan_telescope(
        0, endpoint(server.port()), alpacacore::vendor::synscan::SynScanVersion::V4);

    driver->connect();
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    CHECK(echo_attempts->load() == 1);  // the stale token was read past, not retried around
    driver->set_connected(false);
}

TEST_CASE("SynScan - an echo that comes well after a stale reply is waited for within the response timeout",
          "[synscan][telescope][async]") {
    // The read past a stale token waits for the rest of the response timeout, not a fixed short read: here the
    // handset's echo comes 150 ms after the stale token, and the connect must accept it without spending its retry.
    auto echo_attempts = std::make_shared<std::atomic<int>>(0);
    auto stale_sent = std::make_shared<std::atomic<bool>>(false);
    alpacacore::test::FakeMountServer server([echo_attempts, stale_sent](const std::string& chunk) -> std::string {
        if (chunk.empty()) return "0#";
        switch (chunk[0]) {
            case 'K':
                if (echo_attempts->fetch_add(1) == 0) {
                    stale_sent->store(true);
                    return "12AB0500,20000500#";  // the stale token; the echo is pushed later
                }
                return std::string(1, chunk.size() > 1 ? chunk[1] : 'K') + "#";
            case 'V':
                return "042A00#";
            case 'h':  // the binary replies, so no handshake read waits out the long timeout below
                return alpacacore::test::synscan_time_reply();
            case 'w':
                return alpacacore::test::synscan_site_reply();
            case 'e':
            case 'E':
            case 'z':
            case 'Z':
                return "12AB0500,20000500#";
            default:
                return "0#";
        }
    });
    REQUIRE(server.ok());
    auto info = endpoint(server.port());
    info.response_timeout_ms = 3000;  // far longer than the 150 ms the echo is late
    auto driver =
        alpacacore::vendor::synscan::create_synscan_telescope(0, info, alpacacore::vendor::synscan::SynScanVersion::V4);

    driver->connect();
    REQUIRE(wait_until([&] { return stale_sent->load(); }, 5s));
    // Real time: the late echo is the fake handset's, read by the wrapper's steady_clock deadline (decision 0005
    // rule 6), not a driver timer.
    std::this_thread::sleep_for(150ms);
    server.push("B#");
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    CHECK(echo_attempts->load() == 1);  // the late echo was read, not retried around
    driver->set_connected(false);
}

TEST_CASE("SynScan - a persistently garbled echo fails the connect rather than proceeding",
          "[synscan][telescope][async]") {
    // Two wrong-but-framed replies in a row must fail the connect, not be
    // accepted as "probably a handset, continuing" - accepting an unverified
    // reply here is what let a merely-noisy port (something answering SOME
    // '#'-terminated bytes, not necessarily a handset) proceed into the
    // firmware/model/site queries that follow and get individually
    // swallowed, reproducing the original "Connected=true, then every
    // command times out" bug for a narrower trigger (garbled echo instead
    // of total silence) - the exact gap a code review caught on PR #3.
    auto queries = std::make_shared<std::atomic<int>>(0);
    alpacacore::test::FakeMountServer server([queries](const std::string& chunk) -> std::string {
        queries->fetch_add(1);
        if (!chunk.empty() && chunk[0] == 'K') {
            return "X#";  // always wrong, never the echoed byte
        }
        return "0#";
    });
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::synscan::create_synscan_telescope(
        0, endpoint(server.port()), alpacacore::vendor::synscan::SynScanVersion::V4);

    const auto t0 = Clock::now();
    driver->connect();
    REQUIRE(wait_until([&] { return !driver->get_connecting(); }, 5s));
    const auto connect_ms = std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now() - t0).count();
    CHECK_FALSE(driver->get_connected());
    CHECK(connect_ms < 1000);     // two quick mismatched replies, not five swallowed query timeouts
    CHECK(queries->load() == 2);  // only the two echo attempts - never firmware/model/site
}

TEST_CASE("SynScan - Name carries the model once connected", "[synscan][telescope][async]") {
    // PR #278: a mount reachable over both the hand controller and the
    // direct motor-controller path resolves to the same model string in
    // both drivers. Decision 0024 gives both the same Name; the Description
    // tells them apart.
    auto st = make_handset();
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::synscan::create_synscan_telescope(
        0, endpoint(server.port()), alpacacore::vendor::synscan::SynScanVersion::V4);
    CHECK(driver->get_name() == "Sky-Watcher Telescope");  // no model known yet
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    CHECK(driver->get_name() == "Sky-Watcher EQM-35 Pro");  // fake answers model id 50
    REQUIRE(alpacacore::test::settle_connected(*driver, false, std::chrono::seconds(10)));
}

// Decision 0024. Falsified by: synscan_telescope_driver.cpp synscan_model_id_to_name() returning "Mount (ID n)" for an
// id not in its table.
TEST_CASE("SynScan - an unknown model id is named Sky-Watcher Telescope", "[synscan][telescope][async]") {
    auto st = make_handset();
    st->model_id.store(77);  // in no row of the V3/V4 table
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::synscan::create_synscan_telescope(
        0, endpoint(server.port()), alpacacore::vendor::synscan::SynScanVersion::V4);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    CHECK(driver->get_name() == "Sky-Watcher Telescope");
    REQUIRE(alpacacore::test::settle_connected(*driver, false, std::chrono::seconds(10)));
}

TEST_CASE("SynScan async - Park returns immediately, AtPark flips when the slew ends", "[synscan][telescope][async]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::synscan::create_synscan_telescope_with_site(
        0, endpoint(server.port()), alpacacore::vendor::synscan::SynScanVersion::V4, std::nullopt, std::nullopt,
        std::nullopt, std::nullopt, alpacacore::vendor::synscan::SynScanAlignmentSetting::Auto, clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    REQUIRE_FALSE(driver->get_at_park());

    const auto t0 = Clock::now();
    driver->park();
    const auto park_ms = std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now() - t0).count();
    CHECK(park_ms < 1000);           // ConformU 4.5 STANDARD target for an async initiator
    REQUIRE(driver->get_slewing());  // parking reports Slewing until AtPark
    REQUIRE_FALSE(driver->get_at_park());
    CHECK_FALSE(driver->get_at_home());
    REQUIRE(wait_until([&] { return st->goto_seen.load(); }, 5s));  // the GOTO was dispatched
    // Park while a park is in flight is a no-op: the running slew is neither
    // cancelled nor restarted (still exactly one GOTO on the wire).
    driver->park();
    REQUIRE(driver->get_slewing());
    REQUIRE_FALSE(driver->get_at_park());
    // The task is parked on its first poll: a second GOTO would be on the wire by now.
    REQUIRE(clock.wait_for_waiters(1, std::chrono::seconds(5)));
    CHECK(st->goto_count.load() == 1);

    REQUIRE(advance_until(clock, [&] { return driver->get_at_park(); }));
    REQUIRE_FALSE(driver->get_slewing());
    REQUIRE_FALSE(driver->get_tracking());  // park stops tracking
    CHECK_FALSE(driver->get_at_home());

    driver->park();  // second Park on a parked mount is harmless
    REQUIRE(driver->get_at_park());
    REQUIRE_FALSE(driver->get_slewing());

    driver->unpark();
    REQUIRE_FALSE(driver->get_at_park());
    driver->set_connected(false);
}

// The settle time runs after the park GOTO ends, before AtPark: a 5 s settle parks 5 s of virtual time later than none.
// Virtual time moves only while the Park body waits on the clock, so both parks take the same steps but the settle.
TEST_CASE("SynScan async - Park waits the slew settle time before AtPark", "[synscan][telescope][async][park]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    ParkBodyThread park_body;
    auto driver = alpacacore::vendor::synscan::create_synscan_telescope_with_site(
        0, endpoint(server.port()), alpacacore::vendor::synscan::SynScanVersion::V4, std::nullopt, std::nullopt,
        std::nullopt, std::nullopt, alpacacore::vendor::synscan::SynScanAlignmentSetting::Auto, clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    park_body.install(*driver);
    const auto park_time = [&](int settle_seconds) {
        driver->set_slew_settle_time(settle_seconds);
        const auto start = clock.now();
        driver->park();
        REQUIRE(park_body.finish(clock));
        REQUIRE(driver->get_at_park());
        const auto took = clock.now() - start;
        driver->unpark();
        return took;
    };
    const auto without_settle = park_time(0);
    const auto with_settle = park_time(5);
    INFO("park without settle " << std::chrono::duration<double>(without_settle).count() << " s, with a 5 s settle "
                                << std::chrono::duration<double>(with_settle).count() << " s");
    CHECK(with_settle - without_settle >= std::chrono::seconds(5));
    CHECK(with_settle - without_settle <= std::chrono::seconds(5) + std::chrono::milliseconds(300));
    driver->set_connected(false);
}

// #2824: the park deadline is the shared slew budget (util::park_time_budget(), 300 s), and its stop is verified.
TEST_CASE("SynScan async - a park still slewing at the 300 s slew budget is stopped, and the stop is verified",
          "[synscan][telescope][async][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    st->goto_never_ends.store(true);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::synscan::create_synscan_telescope_with_site(
        0, endpoint(server.port()), alpacacore::vendor::synscan::SynScanVersion::V4, std::nullopt, std::nullopt,
        std::nullopt, std::nullopt, alpacacore::vendor::synscan::SynScanAlignmentSetting::Auto, clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    const auto parked_at = clock.now();
    driver->park();
    REQUIRE(wait_until([&] { return st->goto_seen.load(); }, 5s));
    REQUIRE(advance_until(clock, [&] { return st->command_count('M') > 0; }, 2s));
    CHECK(clock.now() - parked_at >= 300s);
    std::string message;
    REQUIRE(advance_until(clock, [&] {
        try {
            (void)driver->get_slewing();
            return false;
        } catch (const alpacacore::AlpacaException& ex) {
            message = ex.what();
            return true;
        }
    }));
    CHECK(message.find("Park slew timed out after 300s") != std::string::npos);
    CHECK_FALSE(driver->get_at_park());
    driver->set_connected(false);
}

TEST_CASE("SynScan async - Park survives dropped status replies below the threshold", "[synscan][telescope][async]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    ParkBodyThread body;
    auto driver = alpacacore::vendor::synscan::create_synscan_telescope_with_site(
        0, endpoint(server.port()), alpacacore::vendor::synscan::SynScanVersion::V4, std::nullopt, std::nullopt,
        std::nullopt, std::nullopt, alpacacore::vendor::synscan::SynScanAlignmentSetting::Auto, clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);
    body.install(*driver);
    driver->park();
    REQUIRE(wait_until([&] { return st->goto_seen.load(); }, 5s));
    st->drop_slew_status.store(2);
    REQUIRE(body.finish(clock));
    CHECK(driver->get_at_park());
    CHECK(st->drop_slew_status.load() == 0);  // both drops were consumed by Park polls
    driver->set_connected(false);
}

TEST_CASE("SynScan async - Park failure count resets on a good status reply", "[synscan][telescope][async]") {
    alpacacore::test::FakeTaskClock clock;
    std::atomic<int> status_reads{0};
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    ParkBodyThread body;
    auto driver = alpacacore::vendor::synscan::create_synscan_telescope_with_site(
        0, endpoint(server.port()), alpacacore::vendor::synscan::SynScanVersion::V4, std::nullopt, std::nullopt,
        std::nullopt, std::nullopt, alpacacore::vendor::synscan::SynScanAlignmentSetting::Auto, clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);
    body.install(*driver);
    // Only Park reads L now. Choose each answer on the server thread, before the fake consumes this command.
    // The third reply reports still moving. The fourth and fifth disappear; the sixth reports the landing.
    {
        std::lock_guard<std::mutex> lock(st->before_reply_mutex);
        st->before_reply = [state = st.get(), &status_reads](const std::string& command) {
            if (command != "L" || !state->goto_seen.load()) return;
            const int read = ++status_reads;
            state->drop_slew_status = read == 1 || read == 2 || read == 4 || read == 5 ? 1 : 0;
            state->goto_never_ends = read == 3;
        };
    }
    driver->park();
    REQUIRE(body.finish(clock));
    CHECK(status_reads.load() >= 6);
    CHECK(driver->get_at_park());
    driver->set_connected(false);
}

TEST_CASE("SynScan async - a new Park starts its failure count at zero", "[synscan][telescope][async]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    ParkBodyThread body;
    auto driver = alpacacore::vendor::synscan::create_synscan_telescope_with_site(
        0, endpoint(server.port()), alpacacore::vendor::synscan::SynScanVersion::V4, std::nullopt, std::nullopt,
        std::nullopt, std::nullopt, alpacacore::vendor::synscan::SynScanAlignmentSetting::Auto, clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);
    body.install(*driver);
    driver->park();
    REQUIRE(wait_until([&] { return st->goto_seen.load(); }, 5s));
    st->drop_slew_status.store(3);
    REQUIRE(body.finish(clock));
    alpacacore::test::require_alpaca_error([&] { (void)driver->get_slewing(); },
                                           alpacacore::AlpacaError::DriverException);
    st->drop_slew_status.store(0);
    st->goto_seen.store(false);
    // The second Park meets one dropped reply; a count left at three would fail it at once.
    driver->park();
    REQUIRE(wait_until([&] { return st->goto_seen.load(); }, 5s));
    st->drop_slew_status.store(1);
    REQUIRE(body.finish(clock));
    CHECK(driver->get_at_park());
    driver->set_connected(false);
}

TEST_CASE("SynScan async - Park fails after three consecutive dropped status replies", "[synscan][telescope][async]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    ParkBodyThread body;
    auto driver = alpacacore::vendor::synscan::create_synscan_telescope_with_site(
        0, endpoint(server.port()), alpacacore::vendor::synscan::SynScanVersion::V4, std::nullopt, std::nullopt,
        std::nullopt, std::nullopt, alpacacore::vendor::synscan::SynScanAlignmentSetting::Auto, clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);
    body.install(*driver);
    driver->park();
    REQUIRE(wait_until([&] { return st->goto_seen.load(); }, 5s));
    // Exactly three: the stop after the failure is verified (#2412), and its reads must answer.
    st->drop_slew_status.store(3);
    // The failed Park surfaces on the next Slewing read as its stored error.
    REQUIRE(body.finish(clock));
    alpacacore::test::require_alpaca_error([&] { (void)driver->get_slewing(); },
                                           alpacacore::AlpacaError::DriverException);
    CHECK_FALSE(driver->get_at_park());
    CHECK(st->drop_slew_status.load() == 0);  // three dropped polls failed it
    driver->set_connected(false);
}

TEST_CASE("SynScan SetPark - parked hour angle follows sidereal-time shifts", "[synscan][telescope][park]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::synscan::create_synscan_telescope_with_site(
        0, endpoint(server.port()), alpacacore::vendor::synscan::SynScanVersion::V4, std::nullopt, std::nullopt,
        std::nullopt, std::nullopt, alpacacore::vendor::synscan::SynScanAlignmentSetting::Auto, clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));

    // Pinned sidereal wall time: a real second between the two calls moved the target by 0xC300 counts (#976).
    const auto wall = std::chrono::system_clock::time_point{std::chrono::seconds(1800000000)};
    alpacacore::vendor::synscan::set_sidereal_wall_clock_for_testing(*driver, [wall] { return wall; });

    driver->set_park();                      // mechanical position is RA=0, Dec=0 at longitude 0
    st->set_position("40000000,00000000#");  // six hours later, the same mount position reads RA=6h
    driver->set_site_longitude(90.0);        // longitude +90 degrees has the same six-hour LST effect
    driver->park();
    REQUIRE(wait_until([&] { return st->goto_count.load() > 0; }, 5s));

    const auto gotos = st->goto_snapshot();
    REQUIRE(gotos.size() == 1);
    INFO("Park GOTO after a six-hour sidereal shift: " << gotos.front());
    check_six_hour_park_goto(gotos.front());
    driver->set_connected(false);
}

TEST_CASE("SynScan SetPark - Park follows the injected sidereal wall clock", "[synscan][telescope][park]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::synscan::create_synscan_telescope_with_site(
        0, endpoint(server.port()), alpacacore::vendor::synscan::SynScanVersion::V4, std::nullopt, std::nullopt,
        std::nullopt, std::nullopt, alpacacore::vendor::synscan::SynScanAlignmentSetting::Auto, clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));

    // The wall time moves between SetPark and Park: six sidereal hours is 21541 s of wall time.
    auto wall_seconds = std::make_shared<std::atomic<long long>>(1800000000);
    alpacacore::vendor::synscan::set_sidereal_wall_clock_for_testing(*driver, [wall_seconds] {
        return std::chrono::system_clock::time_point{std::chrono::seconds(wall_seconds->load())};
    });

    driver->set_park();  // mechanical position is RA=0, Dec=0 at longitude 0
    wall_seconds->fetch_add(21541);
    driver->park();
    REQUIRE(wait_until([&] { return st->goto_count.load() > 0; }, 5s));

    const auto gotos = st->goto_snapshot();
    REQUIRE(gotos.size() == 1);
    INFO("Park GOTO six sidereal hours after SetPark: " << gotos.front());
    CHECK(std::abs(goto_ra_hours(gotos.front()) - 6.0) < 0.01);
    driver->set_connected(false);
}

TEST_CASE("SynScan SetPark - Alt-Az mount retains azimuth and altitude", "[synscan][telescope][park]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    st->model_id.store(128);  // AZ GOTO
    st->set_position("40000000,20000000#");
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::synscan::create_synscan_telescope_with_site(
        0, endpoint(server.port()), alpacacore::vendor::synscan::SynScanVersion::V4, std::nullopt, std::nullopt,
        std::nullopt, std::nullopt, alpacacore::vendor::synscan::SynScanAlignmentSetting::Auto, clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));

    driver->set_park();
    st->set_position("00000000,00000000#");
    driver->park();
    REQUIRE(wait_until([&] { return st->goto_count.load() > 0; }, 5s));

    const auto gotos = st->goto_snapshot();
    REQUIRE(gotos.size() == 1);
    INFO("Alt-Az Park GOTO: " << gotos.front());
    CHECK((gotos.front() == "b40000000,20000000" || gotos.front() == "B4000,2000"));
    driver->set_connected(false);
}

TEST_CASE("SynScan SetPark - AZ-EQ park follows the configured alignment mode (#860)", "[synscan][telescope][park]") {
    using alpacacore::vendor::synscan::SynScanAlignmentSetting;
    {
        // Alt-Az: the park keeps azimuth and altitude, as on an AZ GOTO mount.
        alpacacore::test::FakeTaskClock clock;
        auto st = make_handset(clock);
        st->model_id.store(5);  // AZ-EQ6
        st->set_position("40000000,20000000#");
        alpacacore::test::FakeMountServer server(st->responder());
        REQUIRE(server.ok());
        auto driver = alpacacore::vendor::synscan::create_synscan_telescope_with_site(
            0, endpoint(server.port()), alpacacore::vendor::synscan::SynScanVersion::V4, std::nullopt, std::nullopt,
            std::nullopt, std::nullopt, SynScanAlignmentSetting::AltAz, clock);
        REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));

        driver->set_park();
        st->set_position("00000000,00000000#");
        driver->park();
        REQUIRE(wait_until([&] { return st->goto_count.load() > 0; }, 5s));

        const auto gotos = st->goto_snapshot();
        REQUIRE(gotos.size() == 1);
        INFO("AZ-EQ Alt-Az Park GOTO: " << gotos.front());
        CHECK((gotos.front() == "b40000000,20000000" || gotos.front() == "B4000,2000"));
        driver->set_connected(false);
    }
    {
        // Equatorial: the park keeps the hour angle, so a sidereal shift moves the RA target.
        alpacacore::test::FakeTaskClock clock;
        auto st = make_handset(clock);
        st->model_id.store(6);  // AZ-EQ5
        alpacacore::test::FakeMountServer server(st->responder());
        REQUIRE(server.ok());
        auto driver = alpacacore::vendor::synscan::create_synscan_telescope_with_site(
            0, endpoint(server.port()), alpacacore::vendor::synscan::SynScanVersion::V4, std::nullopt, std::nullopt,
            std::nullopt, std::nullopt, SynScanAlignmentSetting::Equatorial, clock);
        REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));

        // Pin the sidereal wall time (a real clock passing a second between the two calls moved the target by
        // 0xC300 counts, #976), so the 90 degree longitude shift is the only sidereal change the target follows.
        const auto wall = std::chrono::system_clock::time_point{std::chrono::seconds(1800000000)};
        alpacacore::vendor::synscan::set_sidereal_wall_clock_for_testing(*driver, [wall] { return wall; });

        driver->set_park();                      // mechanical position is RA=0, Dec=0 at longitude 0
        st->set_position("40000000,00000000#");  // six hours later, the same mount position reads RA=6h
        driver->set_site_longitude(90.0);        // longitude +90 degrees has the same six-hour LST effect
        driver->park();
        REQUIRE(wait_until([&] { return st->goto_count.load() > 0; }, 5s));

        const auto gotos = st->goto_snapshot();
        REQUIRE(gotos.size() == 1);
        INFO("AZ-EQ equatorial Park GOTO after a six-hour sidereal shift: " << gotos.front());
        check_six_hour_park_goto(gotos.front());
        driver->set_connected(false);
    }
}

TEST_CASE("SynScan ambiguous or unknown mount - Park keeps the RA/Dec fallback", "[synscan][telescope][park]") {
    for (const auto model_id :
         {static_cast<unsigned char>(5), static_cast<unsigned char>(6), static_cast<unsigned char>(255)}) {
        for (const bool set_park_first : {false, true}) {
            alpacacore::test::FakeTaskClock clock;
            auto st = make_handset(clock);
            st->model_id.store(model_id);
            alpacacore::test::FakeMountServer server(st->responder());
            REQUIRE(server.ok());
            auto driver = alpacacore::vendor::synscan::create_synscan_telescope_with_site(
                0, endpoint(server.port()), alpacacore::vendor::synscan::SynScanVersion::V4, std::nullopt, std::nullopt,
                std::nullopt, std::nullopt, alpacacore::vendor::synscan::SynScanAlignmentSetting::Auto, clock);
            REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
            if (set_park_first) {
                CHECK_NOTHROW(driver->set_park());
            }
            CHECK_NOTHROW(driver->park());
            REQUIRE(wait_until([&] { return st->goto_count.load() > 0; }, 5s));
            driver->set_connected(false);
        }
    }
}

TEST_CASE("SynScan equatorial mount without a site - Park keeps the RA/Dec fallback", "[synscan][telescope][park]") {
    for (const bool set_park_first : {false, true}) {
        alpacacore::test::FakeTaskClock clock;
        auto st = make_handset(clock);  // model 50, EQM-35 Pro: known equatorial
        st->no_location.store(true);
        alpacacore::test::FakeMountServer server(st->responder());
        REQUIRE(server.ok());
        auto driver = alpacacore::vendor::synscan::create_synscan_telescope_with_site(
            0, endpoint(server.port()), alpacacore::vendor::synscan::SynScanVersion::V4, std::nullopt, std::nullopt,
            std::nullopt, std::nullopt, alpacacore::vendor::synscan::SynScanAlignmentSetting::Auto, clock);
        REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
        if (set_park_first) {
            CHECK_NOTHROW(driver->set_park());
        }
        CHECK_NOTHROW(driver->park());
        REQUIRE(wait_until([&] { return st->goto_count.load() > 0; }, 5s));
        driver->set_connected(false);
    }
}

TEST_CASE("SynScan equatorial mount without a site - Park slews to the saved RA and Dec",
          "[synscan][telescope][park]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    st->no_location.store(true);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::synscan::create_synscan_telescope_with_site(
        0, endpoint(server.port()), alpacacore::vendor::synscan::SynScanVersion::V4, std::nullopt, std::nullopt,
        std::nullopt, std::nullopt, alpacacore::vendor::synscan::SynScanAlignmentSetting::Auto, clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    st->set_position("40000000,10000000#");  // RA 6 h, Dec 22.5 degrees
    driver->set_park();
    driver->park();
    REQUIRE(wait_until([&] { return st->goto_count.load() > 0; }, 5s));

    const auto gotos = st->goto_snapshot();
    REQUIRE(gotos.size() == 1);
    INFO("Park GOTO: " << gotos.front());
    CHECK(gotos.front().substr(gotos.front().find(',')) == ",10000000");
    CHECK(goto_ra_hours(gotos.front()) == Catch::Approx(6.0).margin(0.001));
    driver->set_connected(false);
}

TEST_CASE("SynScan hour-angle park after a reconnect without a site - Park uses the last known longitude",
          "[synscan][telescope][park]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::synscan::create_synscan_telescope_with_site(
        0, endpoint(server.port()), alpacacore::vendor::synscan::SynScanVersion::V4, std::nullopt, std::nullopt,
        std::nullopt, std::nullopt, alpacacore::vendor::synscan::SynScanAlignmentSetting::Auto, clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    REQUIRE_NOTHROW(driver->set_park());  // RA=0 at longitude 0: saved as an hour angle
    driver->set_site_longitude(90.0);     // the last known longitude is now +90 degrees
    REQUIRE(alpacacore::test::settle_connected(*driver, false, std::chrono::seconds(10)));

    st->no_location.store(true);  // the reconnected handset reports no site
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    CHECK_NOTHROW(driver->park());
    REQUIRE(wait_until([&] { return st->goto_count.load() > 0; }, 5s));

    // Same mechanical position at +90 degrees longitude reads RA=6h, plus the
    // sidereal time the reconnect took (an RA/Dec fallback would read 0h).
    const auto gotos = st->goto_snapshot();
    REQUIRE(gotos.size() == 1);
    INFO("Park GOTO after a reconnect without a site: " << gotos.front());
    CHECK(std::abs(goto_ra_hours(gotos.front()) - 6.0) < 0.01);
    driver->set_connected(false);
}

namespace {

// #3204: Park with no SetPark goes to the default park position, computed at each Park. The sidereal wall time is
// pinned, so an equatorial default's RA (LST - 6 h at longitude 0) is exact.
const auto kDefaultParkWall = std::chrono::system_clock::time_point{std::chrono::seconds(1800000000)};

// Dec, or altitude for "b"/"B", in signed degrees of a SynScan GOTO command.
double goto_second_degrees(const std::string& cmd) {
    const bool precise = cmd.front() == 'r' || cmd.front() == 'b';
    const std::string hex = cmd.substr(cmd.find(',') + 1, precise ? 8 : 4);
    const double degrees =
        static_cast<double>(std::stoul(hex, nullptr, 16)) / (precise ? 4294967296.0 : 65536.0) * 360.0;
    return degrees > 180.0 ? degrees - 360.0 : degrees;
}

std::unique_ptr<alpacacore::TelescopeDriver> connect_default_park_driver(alpacacore::test::FakeMountServer& server,
                                                                         alpacacore::test::FakeTaskClock& clock) {
    auto driver = alpacacore::vendor::synscan::create_synscan_telescope_with_site(
        0, endpoint(server.port()), alpacacore::vendor::synscan::SynScanVersion::V4, std::nullopt, std::nullopt,
        std::nullopt, std::nullopt, alpacacore::vendor::synscan::SynScanAlignmentSetting::Auto, clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    alpacacore::vendor::synscan::set_sidereal_wall_clock_for_testing(*driver, [] { return kDefaultParkWall; });
    return driver;
}

// The pole GOTO counterweights down: Dec +89.5 or -89.5 (0.5 degrees short of the pole, #4173) at hour angle +6 h
// (RA = LST - 6 h at longitude 0).
void check_pole_park_goto(const std::string& cmd, double pole_dec) {
    INFO("Park GOTO: " << cmd);
    CHECK(goto_second_degrees(cmd) == Catch::Approx(pole_dec).margin(0.001));
    const double lst = alpacacore::util::local_sidereal_hours(kDefaultParkWall, 0.0);
    CHECK(std::abs(alpacacore::util::shortest_ra_delta_hours(lst - 6.0, goto_ra_hours(cmd))) < 0.001);
}

}  // namespace

TEST_CASE("SynScan Park without SetPark - a northern equatorial mount parks at the pole at hour angle 6 h",
          "[synscan][telescope][park]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);  // EQM-35 Pro at RA 0, Dec 0; the fake site is latitude 0, longitude 0
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = connect_default_park_driver(server, clock);

    driver->park();
    REQUIRE(advance_until(clock, [&] { return driver->get_at_park(); }));
    const auto gotos = st->goto_snapshot();
    REQUIRE(gotos.size() == 1);
    check_pole_park_goto(gotos.front(), 89.5);
    driver->set_connected(false);
}

TEST_CASE("SynScan Park without SetPark - a southern equatorial mount parks at the south pole",
          "[synscan][telescope][park]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = connect_default_park_driver(server, clock);
    driver->set_site_latitude(-30.0);

    driver->park();
    REQUIRE(advance_until(clock, [&] { return driver->get_at_park(); }));
    const auto gotos = st->goto_snapshot();
    REQUIRE(gotos.size() == 1);
    check_pole_park_goto(gotos.front(), -89.5);
    driver->set_connected(false);
}

// #4173: SetPark with the mount at its home position saves the pole. The GOTO still stops 0.5 degrees short of it, on
// the hour-angle target (a known site) and on the saved RA and Dec (no site), and the Park lands on what was sent.
TEST_CASE("SynScan Park after SetPark at the pole - the GOTO stops 0.5 degrees short of the pole",
          "[synscan][telescope][park]") {
    struct Case {
        const char* position;
        double dec;
        bool site;
    };
    const auto c = GENERATE(Case{"40000000,40000000#", 89.5, true}, Case{"40000000,C0000000#", -89.5, true},
                            Case{"40000000,C0000000#", -89.5, false}, Case{"40000000,20000000#", 45.0, true});
    CAPTURE(c.position, c.site);
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    st->no_location.store(!c.site);
    st->set_position(c.position);  // RA 6 h
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = connect_default_park_driver(server, clock);

    driver->set_park();
    driver->park();
    REQUIRE(advance_until(clock, [&] { return driver->get_at_park(); }));
    const auto gotos = st->goto_snapshot();
    REQUIRE(gotos.size() == 1);
    INFO("Park GOTO: " << gotos.front());
    CHECK(goto_second_degrees(gotos.front()) == Catch::Approx(c.dec).margin(0.001));
    CHECK(goto_ra_hours(gotos.front()) == Catch::Approx(6.0).margin(0.001));
    driver->set_connected(false);
}

TEST_CASE("SynScan Park without SetPark - an Alt-Az mount parks at Az 0, Alt 0", "[synscan][telescope][park]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    st->model_id.store(128);  // AZ GOTO
    st->set_position("40000000,20000000#");
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = connect_default_park_driver(server, clock);

    driver->park();
    REQUIRE(advance_until(clock, [&] { return driver->get_at_park(); }));
    const auto gotos = st->goto_snapshot();
    REQUIRE(gotos.size() == 1);
    INFO("Alt-Az Park GOTO: " << gotos.front());
    CHECK((gotos.front() == "b00000000,00000000" || gotos.front() == "B0000,0000"));
    driver->set_connected(false);
}

// #3371: the handset leaves the Alt-Az GOTO of a Park unanswered. The Park fails with that, and its stops go out.
// Falsified by: synscan_telescope_driver.cpp send_goto_in_turn_locked() without the rethrow of CommandUnanswered (the
// Park goes on, and fails later with the distance to the park position).
TEST_CASE("SynScan Park - an Alt-Az Park whose GOTO gets no answer fails and stops the mount (#3371)",
          "[synscan][telescope][park][parkfailure]") {
    std::atomic<int> altaz_gotos{0};
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    st->model_id.store(128);  // AZ GOTO
    st->set_position("40000000,20000000#");
    st->reject_goto.store(true);
    st->before_reply = [&altaz_gotos](const std::string& command) {
        if (!command.empty() && (command[0] == 'b' || command[0] == 'B')) ++altaz_gotos;
    };
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = connect_default_park_driver(server, clock);
    const int stops = st->command_count('M');

    driver->park();
    std::string message;
    REQUIRE(advance_until(clock, [&] {
        try {
            (void)driver->get_slewing();
            return false;
        } catch (const alpacacore::AlpacaException& ex) {
            message = ex.what();
            return true;
        }
    }));
    INFO(message);
    CHECK(message.find("Timeout waiting for SynScan response") != std::string::npos);
    CHECK(st->goto_held.load());
    CHECK(altaz_gotos.load() == 1);  // not repeated
    CHECK(st->command_count('M') > stops);
    CHECK_FALSE(driver->get_at_park());
    driver->set_connected(false);
}

TEST_CASE("SynScan Park without SetPark - a second Park after a slew elsewhere goes to the pole again",
          "[synscan][telescope][park]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = connect_default_park_driver(server, clock);

    driver->park();
    REQUIRE(advance_until(clock, [&] { return driver->get_at_park(); }));
    driver->unpark();
    st->set_position("20000000,10000000#");  // the mount was moved to RA 3 h, Dec 22.5
    driver->park();
    REQUIRE(advance_until(clock, [&] { return driver->get_at_park(); }));
    const auto gotos = st->goto_snapshot();
    REQUIRE(gotos.size() == 2);
    check_pole_park_goto(gotos.back(), 89.5);
    driver->set_connected(false);
}

TEST_CASE("SynScan Park without SetPark - an unknown alignment with no site parks where the mount is and warns",
          "[synscan][telescope][park]") {
    std::atomic<int> warnings{0};
    using alpacacore::logging::LogLevel;
    const alpacacore::test::CaseLogSink sink(LogLevel::Warn,
                                             [&](LogLevel level, std::string_view component, std::string_view message) {
                                                 if (level == LogLevel::Warn && component == "SynScan" &&
                                                     message.find("Park: no site is known") != std::string_view::npos) {
                                                     ++warnings;
                                                 }
                                             });
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    st->model_id.store(255);  // no alignment the driver can name
    st->no_location.store(true);
    st->set_position("40000000,10000000#");  // RA 6 h, Dec 22.5
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    ParkBodyThread park;
    auto driver = connect_default_park_driver(server, clock);
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);
    park.install(*driver);

    driver->park();
    REQUIRE(park.finish(clock));
    REQUIRE(driver->get_at_park());
    const auto gotos = st->goto_snapshot();
    REQUIRE(gotos.size() == 1);
    INFO("Park GOTO: " << gotos.front());
    CHECK(goto_ra_hours(gotos.front()) == Catch::Approx(6.0).margin(0.001));
    CHECK(goto_second_degrees(gotos.front()) == Catch::Approx(22.5).margin(0.001));
    CHECK(warnings.load() == 1);

    // The fallback was for one Park only. With a site available again the next Park retries the default.
    driver->unpark();
    st->no_location.store(false);
    clock.advance(3s);
    driver->park();
    REQUIRE(park.finish(clock));
    REQUIRE(driver->get_at_park());
    const auto retried = st->goto_snapshot();
    REQUIRE(retried.size() == 2);
    check_pole_park_goto(retried.back(), 89.5);
    driver->set_connected(false);
}

TEST_CASE("SynScan async - Unpark during a park cancels it", "[synscan][telescope][async]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::synscan::create_synscan_telescope_with_site(
        0, endpoint(server.port()), alpacacore::vendor::synscan::SynScanVersion::V4, std::nullopt, std::nullopt,
        std::nullopt, std::nullopt, alpacacore::vendor::synscan::SynScanAlignmentSetting::Auto, clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));

    driver->park();
    REQUIRE(driver->get_slewing());
    alpacacore::test::call_stepping(clock, [&] { driver->unpark(); });  // its park stop is verified (#2412)
    REQUIRE_FALSE(driver->get_at_park());
    REQUIRE(wait_until([&] { return !driver->get_slewing(); }, 5s));
    // The cancelled park task must never flip AtPark afterwards.
    // Virtual time well past the GOTO and the start grace.
    CHECK_FALSE(advance_until(clock, [&] { return driver->get_at_park(); }, std::chrono::milliseconds(250), 12));
    REQUIRE_FALSE(driver->get_at_park());

    // A park in flight gates motion members like a completed park does, so a
    // slew or axis jog cannot silently clobber it (ParkedException, 0x408).
    driver->park();
    REQUIRE(driver->get_slewing());
    alpacacore::test::require_alpaca_error([&] { driver->move_axis(0, 0.5); },
                                           alpacacore::AlpacaError::InvalidWhileParked);
    alpacacore::test::require_alpaca_error([&] { driver->slew_to_coordinates_async(5.0, 20.0); },
                                           alpacacore::AlpacaError::InvalidWhileParked);
    alpacacore::test::require_alpaca_error([&] { driver->sync_to_coordinates(5.0, 20.0); },
                                           alpacacore::AlpacaError::InvalidWhileParked);
    try {
        driver->move_axis(0, 0.5);
    } catch (const alpacacore::AlpacaException& ex) {
        CHECK(ex.error_code() == alpacacore::AlpacaError::InvalidWhileParked);
    }
    REQUIRE(driver->get_slewing());  // the park is still in flight
    // ...but AbortSlew may cancel it (its stop verified on the task clock, #2412)
    alpacacore::test::abort_slew_stepping(clock, *driver);
    REQUIRE_FALSE(driver->get_at_park());
    REQUIRE(wait_until([&] { return !driver->get_slewing(); }, 5s));

    // Disconnect with a park in flight joins the task cleanly.
    driver->park();
    driver->set_connected(false);
    REQUIRE_FALSE(driver->get_connected());
}

// #742: the three stops Unpark sends to cancel a park in flight (cancel GOTO,
// then both axes to rate 0) sat in one empty catch, and Unpark then set
// Slewing false and returned success. The SynScan stops are blind sends, so a
// silent handset cannot fail them; the fake resets the link instead (every stop
// after that fails).
// Unpark must throw once the park task is joined, and Slewing must not read
// false: the park slew may still be running.
TEST_CASE("SynScan async - Unpark over a lost link reports the stop and Slewing answers NotConnected",
          "[synscan][telescope][async]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::synscan::create_synscan_telescope_with_site(
        0, endpoint(server.port()), alpacacore::vendor::synscan::SynScanVersion::V4, std::nullopt, std::nullopt,
        std::nullopt, std::nullopt, alpacacore::vendor::synscan::SynScanAlignmentSetting::Auto, clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));

    driver->park();
    REQUIRE(driver->get_slewing());
    REQUIRE(wait_until([&] { return st->goto_seen.load(); }, 5s));  // the park slew is on the wire
    REQUIRE(server.drop_connections());

    try {
        driver->unpark();
        FAIL("Unpark returned success although the stops could not be sent");
    } catch (const alpacacore::AlpacaException& ex) {
        CHECK(ex.error_code() == alpacacore::AlpacaError::DriverException);
        CHECK(std::string(ex.what()).rfind("Unpark could not stop the park slew: ", 0) == 0);
    }
    // The reset connection is a lost link at once (decision 0009 rule 2a, #2718): every read answers NotConnected.
    CHECK_FALSE(driver->get_connected());
    try {
        static_cast<void>(driver->get_slewing());
        FAIL("Slewing must not read a value over a lost link");
    } catch (const alpacacore::AlpacaException& ex) {
        CHECK(ex.error_code() == alpacacore::AlpacaError::NotConnected);
    }

    driver->set_connected(false);
}

// #742: when the park task fails (here the GOTO goes unanswered and the link
// drops) it stops the mount; those stops were swallowed and Slewing set false.
// A stop that fails must be logged at ERROR, and Slewing must not read false
// while the mount cannot be reached.
TEST_CASE("SynScan async - a park over a lost link logs the stop it could not send and Slewing answers NotConnected",
          "[synscan][telescope][async]") {
    std::atomic<int> stop_errors{0};
    struct SinkGuard {
        alpacacore::logging::LogSink previous = alpacacore::logging::get_log_sink();
        ~SinkGuard() { alpacacore::logging::set_log_sink(previous); }
    } sink_guard;
    alpacacore::logging::set_log_sink(
        [&](alpacacore::logging::LogLevel level, std::string_view component, std::string_view message) {
            if (level == alpacacore::logging::LogLevel::Error && component == "SynScan" &&
                message.find("stop after park failure failed: ") != std::string_view::npos &&
                message.find("the mount may still be moving") != std::string_view::npos) {
                ++stop_errors;
            }
        });

    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    // A long reply timeout leaves the test ample time to drop the link while
    // the driver still waits on the GOTO, so the stops always meet a closed
    // peer.
    auto info = endpoint(server.port());
    info.response_timeout_ms = 2000;
    auto driver = alpacacore::vendor::synscan::create_synscan_telescope_with_site(
        0, info, alpacacore::vendor::synscan::SynScanVersion::V4, std::nullopt, std::nullopt, std::nullopt,
        std::nullopt, alpacacore::vendor::synscan::SynScanAlignmentSetting::Auto, clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));

    st->reject_goto.store(true);
    driver->park();
    // No driver call until the link is down: the park task holds the driver
    // mutex while it waits on the GOTO, so a getter here would block until
    // the GOTO failed and the stops had already gone out on a live link.
    REQUIRE(wait_until([&] { return st->goto_held.load(); }, 5s));
    REQUIRE(server.drop_connections());
    REQUIRE(wait_until([&] { return stop_errors.load() > 0; }, 10s));
    CHECK(stop_errors.load() == 1);
    // The reset connection is a lost link at once (decision 0009 rule 2a, #2718): every read answers NotConnected.
    CHECK_FALSE(driver->get_connected());
    try {
        static_cast<void>(driver->get_slewing());
        FAIL("Slewing must not read a value over a lost link");
    } catch (const alpacacore::AlpacaException& ex) {
        CHECK(ex.error_code() == alpacacore::AlpacaError::NotConnected);
    }

    driver->set_connected(false);
}

// The two cases above on a link that stays up (#2753): the stops fail as a send timeout or EHOSTUNREACH fails them, not
// as a hangup, so the link is not lost and the failure is kept for Slewing.
namespace {
using SynScanSendFault = alpacacore::test::SendFaultGuard<alpacacore::vendor::synscan::SynScanProtocolWrapper>;

// The stops: the cancel-GOTO and the axis rate commands.
bool is_stop_command(const std::string& command) {
    return !command.empty() && (command[0] == 'M' || command[0] == 'P');
}
}  // namespace

// #742: Unpark must throw once the park task is joined, and Slewing must not read false: the park slew may still be
// running.
TEST_CASE("SynScan async - Unpark reports stops it could not send", "[synscan][telescope][async][send-fault]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::synscan::create_synscan_telescope_with_site(
        0, endpoint(server.port()), alpacacore::vendor::synscan::SynScanVersion::V4, std::nullopt, std::nullopt,
        std::nullopt, std::nullopt, alpacacore::vendor::synscan::SynScanAlignmentSetting::Auto, clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));

    driver->park();
    REQUIRE(driver->get_slewing());
    REQUIRE(wait_until([&] { return st->goto_seen.load(); }, 5s));  // the park slew is on the wire
    SynScanSendFault fault(EHOSTUNREACH, is_stop_command);
    fault.arm();

    try {
        driver->unpark();
        FAIL("Unpark returned success although the stops could not be sent");
    } catch (const alpacacore::AlpacaException& ex) {
        CHECK(ex.error_code() == alpacacore::AlpacaError::DriverException);
        CHECK(std::string(ex.what()).rfind("Unpark could not stop the park slew: ", 0) == 0);
    }
    CHECK(fault.failed() >= 1);
    CHECK(driver->get_connected());  // the link stayed up
    CHECK_FALSE(driver->get_at_park());
    try {
        static_cast<void>(driver->get_slewing());
        FAIL("Slewing must surface the failed Unpark stop");
    } catch (const alpacacore::AlpacaException& ex) {
        CHECK(ex.error_code() == alpacacore::AlpacaError::DriverException);
        CHECK(std::string(ex.what()).find("Unpark could not stop") != std::string::npos);
    }

    fault.disarm();
    driver->set_connected(false);
}

// #742: when the park task fails (here the GOTO goes unanswered) it stops the mount; those stops were swallowed and
// Slewing set false. A stop that fails must be logged at ERROR, and Slewing must not read false while the mount cannot
// be reached.
TEST_CASE("SynScan async - a failed park logs the stops it could not send", "[synscan][telescope][async][send-fault]") {
    std::atomic<int> stop_errors{0};
    struct SinkGuard {
        alpacacore::logging::LogSink previous = alpacacore::logging::get_log_sink();
        ~SinkGuard() { alpacacore::logging::set_log_sink(previous); }
    } sink_guard;
    alpacacore::logging::set_log_sink(
        [&](alpacacore::logging::LogLevel level, std::string_view component, std::string_view message) {
            if (level == alpacacore::logging::LogLevel::Error && component == "SynScan" &&
                message.find("stop after park failure failed: ") != std::string_view::npos &&
                message.find("the mount may still be moving") != std::string_view::npos) {
                ++stop_errors;
            }
        });

    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto info = endpoint(server.port());
    info.response_timeout_ms = 2000;
    auto driver = alpacacore::vendor::synscan::create_synscan_telescope_with_site(
        0, info, alpacacore::vendor::synscan::SynScanVersion::V4, std::nullopt, std::nullopt, std::nullopt,
        std::nullopt, alpacacore::vendor::synscan::SynScanAlignmentSetting::Auto, clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));

    st->reject_goto.store(true);
    driver->park();
    // No driver call until the stops are armed: the park task holds the driver mutex while it waits on the GOTO, so a
    // getter here would block until the GOTO failed and the stops had already gone out.
    REQUIRE(wait_until([&] { return st->goto_held.load(); }, 5s));
    SynScanSendFault fault(EHOSTUNREACH, is_stop_command);
    fault.arm();
    REQUIRE(wait_until([&] { return stop_errors.load() > 0; }, 10s));
    CHECK(stop_errors.load() == 1);
    CHECK(driver->get_connected());  // the link stayed up
    CHECK_FALSE(driver->get_at_park());
    try {
        static_cast<void>(driver->get_slewing());
        FAIL("Slewing must surface the failed Park");
    } catch (const alpacacore::AlpacaException& ex) {
        CHECK(ex.error_code() == alpacacore::AlpacaError::DriverException);
        CHECK(std::string(ex.what()).find("stopping after failure failed") != std::string::npos);
    }

    fault.disarm();
    driver->set_connected(false);
}

// A Park whose GOTO the handset refuses fails with its own message when every stop lands: no "stopping after failure
// failed" in the error and nothing at ERROR.
TEST_CASE("SynScan Park - a refused park GOTO whose stops land fails with no stop error",
          "[synscan][telescope][async][parkfailure]") {
    std::atomic<int> stop_errors{0};
    struct SinkGuard {
        alpacacore::logging::LogSink previous = alpacacore::logging::get_log_sink();
        ~SinkGuard() { alpacacore::logging::set_log_sink(previous); }
    } sink_guard;
    alpacacore::logging::set_log_sink(
        [&](alpacacore::logging::LogLevel level, std::string_view component, std::string_view message) {
            if (level == alpacacore::logging::LogLevel::Error && component == "SynScan" &&
                message.find("stop after park failure failed:") != std::string_view::npos) {
                ++stop_errors;
            }
        });
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    st->reject_goto.store(true);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::synscan::create_synscan_telescope_with_site(
        0, endpoint(server.port()), alpacacore::vendor::synscan::SynScanVersion::V4, std::nullopt, std::nullopt,
        std::nullopt, std::nullopt, alpacacore::vendor::synscan::SynScanAlignmentSetting::Auto, clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));

    driver->park();
    std::string message;
    REQUIRE(advance_until(clock, [&] {
        try {
            (void)driver->get_slewing();
            return false;
        } catch (const alpacacore::AlpacaException& ex) {
            message = ex.what();
            return true;
        }
    }));
    CHECK(message.find("stopping after failure failed") == std::string::npos);
    CHECK(stop_errors.load() == 0);
    driver->set_connected(false);
}

TEST_CASE("SynScan async - malformed Park status reply persists through Slewing",
          "[synscan][telescope][async][parkfailure]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    st->invalid_slew_status.store(true);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    // Names the Park body's thread, so each step waits for the body's own wait, not the status poll's: the poll is
    // always parked on the clock, so a waiter count is met while the body is still sending its GOTO (#2561).
    std::atomic<std::thread::id> park_thread{};
    const auto park_ended = std::make_shared<std::atomic<bool>>(false);  // the body thread never outlives it
    auto driver = alpacacore::vendor::synscan::create_synscan_telescope_with_site(
        0, endpoint(server.port()), alpacacore::vendor::synscan::SynScanVersion::V4, std::nullopt, std::nullopt,
        std::nullopt, std::nullopt, alpacacore::vendor::synscan::SynScanAlignmentSetting::Auto, clock);
    alpacacore::vendor::synscan::seams_for_testing(*driver).slew_spawn.set(
        [&park_thread, park_ended](std::function<void()> body) {
            std::thread thread([park_ended, body = std::move(body)] {
                body();
                park_ended->store(true);
            });
            park_thread.store(thread.get_id());
            return thread;
        });
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    // The status poll runs here, once per second of fake time, so its three bad replies latch the fault before the
    // Park's 8 s hold ends. A live poll can be inside one exchange while the steps run, and then latches nothing.
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);

    REQUIRE_NOTHROW(driver->park());
    bool surfaced = false;
    bool at_park_refused = false;
    // 120 steps: the stop after the failed Park is verified on the task clock (#2412).
    for (int i = 0; i < 120 && !surfaced; ++i) {
        REQUIRE((park_ended->load() || clock.wait_for_waiter_thread(park_thread.load(), std::chrono::seconds(5))));
        clock.advance(std::chrono::milliseconds(250));
        REQUIRE(clock.wait_for_woken_settled(std::chrono::seconds(5)));
        if (park_ended->load()) st->invalid_slew_status.store(false);  // the link answers again
        if (i % 4 == 3) {
            alpacacore::vendor::synscan::poll_status_now_for_testing(*driver);
        }
        try {
            (void)driver->get_slewing();
        } catch (const alpacacore::AlpacaException& ex) {
            CHECK(ex.error_code() == alpacacore::AlpacaError::DriverException);
            // The poll's own fault latches first (three bad replies of its own), and Slewing raises it while it
            // stands (#4146). The stored Park error follows once the link answers, with the reply the handset sent.
            const std::string text = ex.what();
            if (text.find("communications compromised") == std::string::npos) {
                CHECK(text.find("Invalid response to SynScan slew-status query") != std::string::npos);
                surfaced = true;
            } else {  // AtPark refuses with the link fault too (decision 0009 rule 1)
                alpacacore::test::require_alpaca_error([&] { (void)driver->get_at_park(); },
                                                       alpacacore::AlpacaError::DriverException);
                at_park_refused = true;
            }
        }
    }
    REQUIRE(surfaced);
    CHECK(st->slew_status_polls.load() > 0);
    CHECK(at_park_refused);
    driver->set_connected(false);
}

TEST_CASE("SynScan async - a Park tracking-stop failure persists through Slewing",
          "[synscan][telescope][async][parkfailure]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    ParkBodyThread park_body;
    auto driver = alpacacore::vendor::synscan::create_synscan_telescope_with_site(
        0, endpoint(server.port()), alpacacore::vendor::synscan::SynScanVersion::V4, std::nullopt, std::nullopt,
        std::nullopt, std::nullopt, alpacacore::vendor::synscan::SynScanAlignmentSetting::Auto, clock);
    park_body.install(*driver);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));

    // Armed before the Park starts, so the first tracking stop the Park sends is refused (#2811).
    st->reject_tracking_stop.store(true);
    REQUIRE_NOTHROW(driver->park());
    bool surfaced = false;
    // Each step waits for the Park body's own wait: on a busy host a waiter count met by the status poll let the
    // 120 steps run out before the body had sent its tracking stop (#2811).
    for (int i = 0; i < 120 && !surfaced; ++i) {
        REQUIRE(park_body.parked(clock));
        clock.advance(std::chrono::milliseconds(250));
        REQUIRE(clock.wait_for_woken_settled(std::chrono::seconds(5)));
        try {
            (void)driver->get_slewing();
        } catch (const alpacacore::AlpacaException& ex) {
            CHECK(ex.error_code() == alpacacore::AlpacaError::DriverException);
            CHECK(std::string(ex.what()).find("stopping tracking failed") != std::string::npos);
            surfaced = true;
        }
    }
    REQUIRE(surfaced);
    CHECK(st->slew_status_polls.load() > 0);
    CHECK(st->tracking_stop_attempts.load() > 0);
    CHECK_FALSE(driver->get_at_park());
    driver->set_connected(false);
}

// #832: a synchronous SlewToCoordinates must notice another client taking the
// mount (AbortSlew, Park, MoveAxis) and throw InvalidOperation instead of
// returning success.
TEST_CASE("SynScan sync slew - superseded by AbortSlew, Park or MoveAxis throws InvalidOperation",
          "[synscan][telescope][async]") {
    using alpacacore::AlpacaException;
    struct Case {
        const char* name;
        std::function<void(alpacacore::TelescopeDriver&, alpacacore::test::FakeTaskClock&)> supersede;
    };
    const Case cases[] = {
        // AbortSlew verifies its stop on the task clock (#2412).
        {"AbortSlew", [](alpacacore::TelescopeDriver& d,
                         alpacacore::test::FakeTaskClock& clock) { alpacacore::test::abort_slew_stepping(clock, d); }},
        {"Park", [](alpacacore::TelescopeDriver& d, alpacacore::test::FakeTaskClock&) { d.park(); }},
        {"MoveAxis", [](alpacacore::TelescopeDriver& d, alpacacore::test::FakeTaskClock&) { d.move_axis(0, 0.5); }},
        // #2263: a MoveAxis claims (or, stopping, cancels) its own axis only; the slew owns both, so either ends it.
        {"MoveAxis Dec", [](alpacacore::TelescopeDriver& d, alpacacore::test::FakeTaskClock&) { d.move_axis(1, 0.5); }},
        {"MoveAxis RA stop",
         [](alpacacore::TelescopeDriver& d, alpacacore::test::FakeTaskClock&) { d.move_axis(0, 0.0); }},
        {"MoveAxis Dec stop",
         [](alpacacore::TelescopeDriver& d, alpacacore::test::FakeTaskClock&) { d.move_axis(1, 0.0); }},
    };
    for (const auto& c : cases) {
        INFO(c.name);
        alpacacore::test::FakeTaskClock clock;
        auto st = make_handset(clock);
        alpacacore::test::FakeMountServer server(st->responder());
        REQUIRE(server.ok());
        auto driver = alpacacore::vendor::synscan::create_synscan_telescope_with_site(
            0, endpoint(server.port()), alpacacore::vendor::synscan::SynScanVersion::V4, std::nullopt, std::nullopt,
            std::nullopt, std::nullopt, alpacacore::vendor::synscan::SynScanAlignmentSetting::Auto, clock);
        REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));

        std::atomic<int> code{-1};
        std::atomic<bool> done{false};
        std::thread slewer([&] {
            try {
                driver->slew_to_coordinates(5.0, 20.0);
                code.store(0);
            } catch (const AlpacaException& e) {
                code.store(static_cast<int>(e.error_code()));
            }
            done.store(true);
        });
        REQUIRE(wait_until([&] { return st->goto_seen.load(); }, 5s));  // the GOTO is on the wire
        c.supersede(*driver, clock);
        // The slewer sleeps on the task clock between polls; step it until it has noticed.
        CHECK(alpacacore::test::wait_for_caller(clock, slewer.get_id(), [&] { return done.load(); }));
        const bool finished = advance_until(clock, [&] { return done.load(); });
        alpacacore::test::join_or_abort(slewer, [&] { return done.load(); }, clock, std::chrono::seconds(1));
        REQUIRE(finished);
        CHECK(code.load() == static_cast<int>(alpacacore::AlpacaError::InvalidOperation));
        driver->set_connected(false);
    }
}

TEST_CASE("SynScan sync slew - uncontended slew returns normally", "[synscan][telescope][async]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::synscan::create_synscan_telescope_with_site(
        0, endpoint(server.port()), alpacacore::vendor::synscan::SynScanVersion::V4, std::nullopt, std::nullopt,
        std::nullopt, std::nullopt, alpacacore::vendor::synscan::SynScanAlignmentSetting::Auto, clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    std::atomic<bool> done{false};
    std::atomic<bool> threw{false};
    std::thread slewer([&] {
        try {
            driver->slew_to_coordinates(5.0, 20.0);
        } catch (const std::exception&) {
            threw.store(true);
        }
        done.store(true);
    });
    // The clock does not know the slewer before its first wait: stepping sooner spends the whole bound without it.
    CHECK(alpacacore::test::wait_for_caller(clock, slewer.get_id(), [&] { return done.load(); }));
    const bool finished = advance_until(clock, [&] { return done.load(); });
    alpacacore::test::join_or_abort(slewer, [&] { return done.load(); }, clock, std::chrono::seconds(1));
    REQUIRE(finished);
    REQUIRE_FALSE(threw.load());
    CHECK(st->goto_count.load() == 1);
    CHECK_FALSE(driver->get_slewing());
    CHECK(driver->get_target_right_ascension() == Catch::Approx(5.0));
    CHECK(driver->get_target_declination() == Catch::Approx(20.0));
    CHECK_FALSE(driver->get_at_home());
    driver->set_connected(false);
}

namespace {
std::unique_ptr<alpacacore::TelescopeDriver> mk(int port, alpacacore::util::TaskClock& clock) {
    return alpacacore::vendor::synscan::create_synscan_telescope_with_site(
        0, endpoint(port), alpacacore::vendor::synscan::SynScanVersion::V4, std::nullopt, std::nullopt, std::nullopt,
        std::nullopt, alpacacore::vendor::synscan::SynScanAlignmentSetting::Auto, clock);
}
}  // namespace

// Steps a Park from its start into its settle time: the GOTO ends after 1.5 s.
static void step_into_settle(alpacacore::test::FakeTaskClock& clock, const ParkBodyThread& park_body) {
    for (int step = 0; step < 20; ++step) {
        REQUIRE(park_body.parked(clock));
        clock.advance(250ms);
        REQUIRE(clock.wait_for_woken_settled(2s));
    }
    REQUIRE(park_body.parked(clock));
}

// #4015: the park position is fixed to the ground, and the handset tracks after a GOTO. With tracking on through the
// settle time, the mount leaves the position that was checked, by 1.2 degrees in 300 s.
TEST_CASE("SynScan Park - the mount stays at the park position through the settle time (#4015)",
          "[synscan][telescope][park]") {
    const int model = GENERATE(128, 50);  // AZ GOTO, EQM-35 Pro
    CAPTURE(model);
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    st->model_id.store(static_cast<unsigned char>(model));
    st->set_position("40000000,20000000#");
    st->sky_drift_arcsec_per_s.store(15.0);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    ParkBodyThread park_body;
    auto driver = mk(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, 10s));
    driver->set_tracking(false);
    driver->set_park();
    const double park_azimuth = driver->get_azimuth();
    st->set_position("50000000,20000000#");
    driver->set_tracking(true);
    driver->set_slew_settle_time(300);
    park_body.install(*driver);
    const auto start = clock.now();
    driver->park();
    step_into_settle(clock, park_body);
    CHECK(driver->get_slewing());  // the settle time runs
    CHECK(st->tracking_mode.load() == 0);
    REQUIRE(park_body.finish(clock));
    CHECK(clock.now() - start >= 300s);
    REQUIRE(driver->get_at_park());
    if (model == 128) CHECK(std::abs(driver->get_azimuth() - park_azimuth) * 3600.0 < 60.0);
    driver->set_connected(false);
}

// #4015: Park stops tracking before its settle time, and an AbortSlew in that time turns on what the client had on.
TEST_CASE("SynScan Park - AbortSlew in the settle time leaves Tracking as the client set it (#4015)",
          "[synscan][telescope][park]") {
    enum class Client : std::uint8_t { On, Off, OffInSettle };
    const auto client = GENERATE(Client::On, Client::Off, Client::OffInSettle);
    CAPTURE(static_cast<int>(client));
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    ParkBodyThread park_body;
    auto driver = mk(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, 10s));
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);
    driver->set_park();
    driver->set_tracking(client != Client::Off);
    driver->set_slew_settle_time(300);
    park_body.install(*driver);
    driver->park();
    step_into_settle(clock, park_body);
    REQUIRE(driver->get_slewing());
    CHECK_FALSE(driver->get_tracking());
    if (client == Client::OffInSettle) driver->set_tracking(false);
    park_body.freeze();
    alpacacore::test::abort_slew_stepping(clock, *driver);
    CHECK(driver->get_tracking() == (client == Client::On));
    CHECK((st->tracking_mode.load() != 0) == (client == Client::On));
    CHECK_FALSE(driver->get_at_park());
    driver->set_connected(false);
}

// #4015: the first Park of a connection, with no Tracking write and no slew before it. Only the status poll has read
// the tracking mode then, and the settle time's AbortSlew must turn that mode on again.
TEST_CASE("SynScan Park - AbortSlew in the settle time of the first Park of a connection keeps Tracking (#4015)",
          "[synscan][telescope][park]") {
    enum class Handset : std::uint8_t { Tracks, ReadInTheGoto, OffSinceTheLastConnection };
    const auto handset = GENERATE(Handset::Tracks, Handset::ReadInTheGoto, Handset::OffSinceTheLastConnection);
    CAPTURE(static_cast<int>(handset));
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    st->tracking_mode.store(2);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    ParkBodyThread park_body;
    auto driver = mk(server.port(), clock);
    if (handset == Handset::OffSinceTheLastConnection) {
        REQUIRE(alpacacore::test::settle_connected(*driver, true, 10s));
        driver->set_tracking(true);
        driver->set_connected(false);
        st->tracking_mode.store(0);  // the keypad
    }
    st->reject_tracking_read.store(handset == Handset::ReadInTheGoto);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, 10s));
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);
    driver->set_park();
    driver->set_slew_settle_time(300);
    park_body.install(*driver);
    driver->park();
    REQUIRE(park_body.parked(clock));
    if (handset == Handset::ReadInTheGoto) {
        st->reject_tracking_read.store(false);
        alpacacore::vendor::synscan::poll_status_now_for_testing(*driver);
    }
    const bool tracks = handset != Handset::OffSinceTheLastConnection;
    CHECK(driver->get_tracking() == tracks);
    step_into_settle(clock, park_body);
    REQUIRE(driver->get_slewing());
    CHECK_FALSE(driver->get_tracking());
    CHECK(st->tracking_mode.load() == 0);
    park_body.freeze();
    alpacacore::test::abort_slew_stepping(clock, *driver);
    CHECK(driver->get_tracking() == tracks);
    CHECK(st->tracking_mode.load() == (tracks ? 2 : 0));
    CHECK_FALSE(driver->get_at_park());
    driver->set_connected(false);
}

// #4015: the link fails in the settle time, when the Park has stopped tracking already. The next Connect stops the
// mount, and it turns on the tracking that the Park turned off.
TEST_CASE("SynScan Park - a Connect after a link loss in the settle time keeps Tracking (#4015)",
          "[synscan][telescope][park]") {
    enum class Tracking : std::uint8_t { WrittenOn, OnBeforeTheConnection, Off };
    enum class Loss : std::uint8_t { ConnectInTheSettleTime, ConnectAfterTheSettleTime, FoundByUnpark, AfterUnpark };
    const auto tracking = GENERATE(Tracking::WrittenOn, Tracking::OnBeforeTheConnection, Tracking::Off);
    const auto loss =
        GENERATE(Loss::ConnectInTheSettleTime, Loss::ConnectAfterTheSettleTime, Loss::FoundByUnpark, Loss::AfterUnpark);
    CAPTURE(static_cast<int>(tracking), static_cast<int>(loss));
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    st->tracking_mode.store(2);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    ParkBodyThread park_body;
    auto driver = mk(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, 10s));
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);
    driver->set_park();
    if (tracking != Tracking::OnBeforeTheConnection) driver->set_tracking(tracking == Tracking::WrittenOn);
    driver->set_slew_settle_time(30);
    park_body.install(*driver);
    driver->park();
    step_into_settle(clock, park_body);
    REQUIRE(driver->get_slewing());
    REQUIRE(st->tracking_mode.load() == 0);
    const auto unpark = [&] {
        alpacacore::test::call_stepping(clock, [&] {
            alpacacore::test::require_alpaca_error([&] { driver->unpark(); }, alpacacore::AlpacaError::DriverException);
        });
    };
    if (loss == Loss::AfterUnpark) {
        st->drift_counts.store(0x10000);  // the stop goes out, and the mount still moves
        unpark();
        REQUIRE(driver->get_connected());
        CHECK_FALSE(driver->get_tracking());
        st->drift_counts.store(0);
    }
    REQUIRE(server.drop_connections());
    if (loss == Loss::FoundByUnpark) {
        unpark();
    } else {
        alpacacore::vendor::synscan::poll_status_now_for_testing(*driver);
    }
    REQUIRE_FALSE(driver->get_connected());
    if (loss == Loss::ConnectAfterTheSettleTime) REQUIRE(park_body.finish(clock));
    alpacacore::test::call_stepping(clock, [&] { driver->set_connected(true); });
    REQUIRE(driver->get_connected());
    const bool tracks = tracking != Tracking::Off;
    CHECK(driver->get_tracking() == tracks);
    CHECK(st->tracking_mode.load() == (tracks ? 2 : 0));
    CHECK_FALSE(driver->get_at_park());
    driver->set_connected(false);
}

// #4015: the handset stops answering after the Park has stopped tracking, and the settle time ends before the driver
// finds the link loss (30 s). The Park must not end at the park position over a mount that does not answer, and the
// next Connect turns on the tracking that the Park turned off.
TEST_CASE("SynScan Park - a handset that is silent when the settle time ends fails the Park and keeps Tracking (#4015)",
          "[synscan][telescope][park]") {
    enum class Silent : std::uint8_t { InTheSettleTime, AtThePositionCheck };
    const auto [tracks, silent] =
        GENERATE(std::pair(true, Silent::InTheSettleTime), std::pair(false, Silent::InTheSettleTime),
                 std::pair(true, Silent::AtThePositionCheck));
    CAPTURE(tracks, static_cast<int>(silent));
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    st->tracking_mode.store(2);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    ParkBodyThread park_body;
    auto driver = mk(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, 10s));
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);
    driver->set_park();
    if (!tracks) driver->set_tracking(false);  // else on since before the connection
    driver->set_slew_settle_time(10);
    if (silent == Silent::AtThePositionCheck) {
        std::lock_guard<std::mutex> lock(st->before_reply_mutex);
        st->before_reply = [state = st.get()](const std::string& command) {
            const bool position =
                !command.empty() && std::string_view("eEzZ").find(command[0]) != std::string_view::npos;
            if (position && state->goto_seen.load()) state->silent.store(true);
        };
    }
    park_body.install(*driver);
    driver->park();
    if (silent == Silent::InTheSettleTime) {
        step_into_settle(clock, park_body);
        REQUIRE(driver->get_slewing());
        REQUIRE(st->tracking_mode.load() == 0);
        st->silent.store(true);
    }
    REQUIRE(park_body.finish(clock));
    REQUIRE(st->tracking_mode.load() == 0);
    REQUIRE(driver->get_connected());  // the driver has not found the loss
    CHECK_FALSE(driver->get_at_park());
    alpacacore::test::require_alpaca_error([&] { (void)driver->get_slewing(); },
                                           alpacacore::AlpacaError::DriverException);
    REQUIRE(st->silent.load());
    for (int poll = 0; poll < 3; ++poll) alpacacore::vendor::synscan::poll_status_now_for_testing(*driver);
    clock.advance(alpacacore::util::kLinkStalenessBound + 1s);
    alpacacore::vendor::synscan::poll_status_now_for_testing(*driver);
    REQUIRE_FALSE(driver->get_connected());
    {
        std::lock_guard<std::mutex> lock(st->before_reply_mutex);
        st->before_reply = nullptr;
    }
    st->silent.store(false);
    alpacacore::test::call_stepping(clock, [&] { driver->set_connected(true); });
    REQUIRE(driver->get_connected());
    CHECK(driver->get_tracking() == tracks);
    CHECK(st->tracking_mode.load() == (tracks ? 2 : 0));
    CHECK_FALSE(driver->get_at_park());
    driver->set_connected(false);
}

// Case A: saved park Dec 0; mount reads Dec +30 deg; GOTO acked, mount never moves.
TEST_CASE("SynScan case A - refused park GOTO must not report AtPark", "[park][synscan]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    ParkBodyThread park_body;
    auto driver = mk(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    const auto wall = std::chrono::system_clock::time_point{std::chrono::seconds(1800000000)};
    alpacacore::vendor::synscan::set_sidereal_wall_clock_for_testing(*driver, [wall] { return wall; });
    driver->set_park();                      // RA 0, Dec 0
    st->set_position("00000000,0AAAAAAB#");  // Dec +30 deg
    st->no_motion.store(true);
    park_body.install(*driver);
    driver->park();
    REQUIRE(park_body.finish(clock));
    alpacacore::test::require_alpaca_error([&] { (void)driver->get_slewing(); },
                                           alpacacore::AlpacaError::DriverException);
    bool at_park = false;
    try {
        at_park = driver->get_at_park();
    } catch (const alpacacore::AlpacaException&) {
    }
    CHECK(st->goto_count.load() >= 1);
    CHECK_FALSE(at_park);
    driver->set_connected(false);
}

TEST_CASE("SynScan case B - already at park target still parks", "[park][synscan]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    ParkBodyThread park_body;
    auto driver = mk(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    const auto wall = std::chrono::system_clock::time_point{std::chrono::seconds(1800000000)};
    alpacacore::vendor::synscan::set_sidereal_wall_clock_for_testing(*driver, [wall] { return wall; });
    driver->set_park();
    st->no_motion.store(true);
    park_body.install(*driver);
    driver->park();
    REQUIRE(park_body.finish(clock));
    bool at_park = false;
    try {
        at_park = driver->get_at_park();
    } catch (const alpacacore::AlpacaException&) {
    }
    CHECK(at_park);
    driver->set_connected(false);
}

// The 8 s start hold keeps the Park polling as slewing while a handset that never reports the park GOTO says idle: the
// Park ends no sooner than the hold, not at the end of its 2 s start grace.
TEST_CASE("SynScan Park - a handset that never reports the park GOTO keeps the Park going until the 8 s hold ends",
          "[park][synscan]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = mk(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    const auto wall = std::chrono::system_clock::time_point{std::chrono::seconds(1800000000)};
    alpacacore::vendor::synscan::set_sidereal_wall_clock_for_testing(*driver, [wall] { return wall; });
    driver->set_park();
    st->no_motion.store(true);
    const auto start = clock.now();
    driver->park();
    REQUIRE(advance_until(clock, [&] { return clock.now() - start >= std::chrono::seconds(5); }));
    CHECK_FALSE(alpacacore::test::park_done(*driver));
    REQUIRE(advance_until(clock, [&] { return alpacacore::test::park_done(*driver); }));
    CHECK(clock.now() - start >= std::chrono::seconds(8));
    driver->set_connected(false);
}

// A dropped `L` reply is not the handset reporting the park GOTO (#3330): the first reply after the GOTO is lost and
// the handset never reports the GOTO, so the Park still ends no sooner than 8 s after it.
TEST_CASE("SynScan Park - a dropped first status reply does not count as the handset reporting the park GOTO (#3330)",
          "[park][synscan][hold-window]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    ParkBodyThread park_body;
    auto driver = mk(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    const auto wall = std::chrono::system_clock::time_point{std::chrono::seconds(1800000000)};
    alpacacore::vendor::synscan::set_sidereal_wall_clock_for_testing(*driver, [wall] { return wall; });
    driver->set_park();
    st->no_motion.store(true);
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);  // only Park reads L
    park_body.install(*driver);
    const auto start = clock.now();
    driver->park();
    REQUIRE(wait_until([&] { return st->goto_seen.load(); }, 5s));
    st->drop_slew_status.store(1);  // the body waits 250 ms on the clock before its first poll
    REQUIRE(park_body.finish(clock));
    CHECK(driver->get_at_park());
    CHECK(st->drop_slew_status.load() == 0);
    CHECK(clock.now() - start >= std::chrono::seconds(8));
    driver->set_connected(false);
}

// Decision 0022 rules 2 and 3 (#3330): a Park lands on the handset's stopped status. The park GOTO is reported for
// 1.5 s, so AtPark reads true and Slewing false before the 8 s hold ends. finish() steps only while the Park body
// waits, so virtual time cannot run past the 1.5 s GOTO before the body's first poll (#2561, #2811).
TEST_CASE("SynScan Park - a park GOTO the handset reports done lands before the 8 s hold ends (#3330)",
          "[park][synscan][hold-window]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    ParkBodyThread park_body;
    auto driver = mk(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    const auto wall = std::chrono::system_clock::time_point{std::chrono::seconds(1800000000)};
    alpacacore::vendor::synscan::set_sidereal_wall_clock_for_testing(*driver, [wall] { return wall; });
    driver->set_park();
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);
    park_body.install(*driver);
    const auto start = clock.now();
    driver->park();
    REQUIRE(park_body.finish(clock));
    CHECK(driver->get_at_park());
    CHECK_FALSE(driver->get_slewing());
    CHECK(clock.now() - start < std::chrono::seconds(8));
    driver->set_connected(false);
}

// The mount is held 3 h of RA from where SetPark stored the park position, and the status poll has read it (a stale
// or unread origin never allows the far-miss repeat, #2763).
void move_mount_away(alpacacore::test::FakeTaskClock& clock, alpacacore::TelescopeDriver& driver,
                     FakeSynScanHandset& st) {
    st.set_position("20000000,00000000#");
    REQUIRE(advance_until(clock, [&] { return std::abs(driver.get_right_ascension() - 3.0) < 0.01; }));
}

TEST_CASE("SynScan - Connect fails when neither initial status sample can publish", "[synscan][telescope][connect]") {
    alpacacore::test::FakeTaskClock clock;
    auto handset = make_handset(clock);
    alpacacore::test::FakeMountServer server(handset->responder());
    REQUIRE(server.ok());
    auto driver = mk(server.port(), clock);
    int samples = 0;
    alpacacore::vendor::synscan::seams_for_testing(*driver).status_poll_after_sample.set([&] {
        ++samples;
        throw std::runtime_error("status sample failed");
    });
    std::string message;
    const int code = alpacacore::test::error_code_of([&] { driver->set_connected(true); }, &message);
    alpacacore::vendor::synscan::seams_for_testing(*driver).status_poll_after_sample.set({});
    CHECK(code == alpacacore::AlpacaError::DriverException);
    CHECK(message == "SynScan status poll did not start");
    CHECK(samples == 2);
    REQUIRE_FALSE(driver->get_connected());
    driver->set_connected(true);
    CHECK(driver->get_connected());
    driver->set_connected(false);
}

TEST_CASE("SynScan - Connected=false cancels a queued Connect before the handshake", "[synscan][telescope][async]") {
    alpacacore::test::FakeTaskClock clock;
    auto handset = make_handset(clock);
    alpacacore::test::FakeMountServer server(handset->responder());
    REQUIRE(server.ok());
    alpacacore::test::Latch closing;
    auto driver = mk(server.port(), clock);
    alpacacore::vendor::synscan::seams_for_testing(*driver).closing.set([&] { closing.block(); });
    int disconnect_error = -1;
    std::jthread disconnect(
        [&] { disconnect_error = alpacacore::test::worker_code_of([&] { driver->set_connected(false); }); });
    const bool disconnect_entered = closing.wait_entered();
    // The setter holds transition_mutex_, so Connect publishes its request and then waits at that mutex.
    driver->connect();
    const bool connect_queued = driver->get_connecting();
    closing.release();
    disconnect.join();
    alpacacore::vendor::synscan::seams_for_testing(*driver).closing.set({});

    REQUIRE(disconnect_entered);
    REQUIRE(connect_queued);
    CHECK(disconnect_error == 0);
    REQUIRE(wait_until([&] { return !driver->get_connecting(); }, 5s));
    CHECK_FALSE(driver->get_connected());
    CHECK(handset->requests.load() == 0);
}

TEST_CASE("SynScan - a failed Park status read after AbortSlew leaves no Park warning", "[park][synscan][send-fault]") {
    using alpacacore::logging::LogLevel;
    std::atomic<int> park_poll_warnings{0};
    struct SinkGuard {
        alpacacore::logging::LogSink previous = alpacacore::logging::get_log_sink();
        ~SinkGuard() { alpacacore::logging::set_log_sink(previous); }
    } sink_guard;
    alpacacore::logging::set_log_sink([&](LogLevel level, std::string_view component, std::string_view message) {
        if (level == LogLevel::Warn && component == "SynScan" &&
            message.starts_with("Park slew status poll failed (")) {
            ++park_poll_warnings;
        }
    });

    alpacacore::test::FakeTaskClock clock;
    auto handset = make_handset(clock);
    alpacacore::test::FakeMountServer server(handset->responder());
    REQUIRE(server.ok());
    ParkBodyThread park_body;
    alpacacore::test::Latch held_read;
    std::atomic<bool> abort_claimed{false};
    std::atomic<bool> failed_after_claim{false};
    SynScanSendFault fail_poll(EHOSTUNREACH, [&](const std::string& command) {
        if (command != "L" || !park_body.on_body_thread()) return false;
        held_read.block();
        failed_after_claim.store(abort_claimed.load());
        return true;
    });
    auto driver = mk(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, 10s));
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);
    driver->set_park();
    park_body.install(*driver);
    fail_poll.arm();
    driver->park();
    REQUIRE(park_body.parked(clock));
    clock.advance(8s);  // Park's Slewing hold expires before the body reads the handset.
    REQUIRE(held_read.wait_entered());

    // AbortSlew claims the slew slot before taking its wire turn. Only then may the old read fail.
    alpacacore::vendor::synscan::seams_for_testing(*driver).wire_turn_wait.set([&] {
        abort_claimed.store(true);
        held_read.release();
    });
    park_body.freeze();
    alpacacore::test::abort_slew_stepping(clock, *driver);
    alpacacore::vendor::synscan::seams_for_testing(*driver).wire_turn_wait.set({});
    driver->set_connected(false);  // Join the old Park body before inspecting its logs.
    CHECK(fail_poll.failed() == 1);
    CHECK(failed_after_claim.load());
    CHECK(park_poll_warnings.load() == 0);
}

TEST_CASE("SynScan Park - AbortSlew during the tracking stop or landing samples leaves the mount unparked",
          "[park][synscan][telescope]") {
    const int held_sample = GENERATE(0, 1, 2);  // tracking stop, target verification, AtPark publication
    alpacacore::test::FakeTaskClock clock;
    auto handset = make_handset(clock);
    alpacacore::test::FakeMountServer server(handset->responder());
    REQUIRE(server.ok());
    ParkBodyThread park_body;
    alpacacore::test::Latch landing;
    std::atomic<int> samples{0};
    std::atomic<bool> tracking_stopped{false};
    std::atomic<bool> abort_claimed{false};
    std::atomic<bool> sample_returned_after_claim{false};
    SynScanSendFault observe(EHOSTUNREACH, [&](const std::string& command) {
        if (park_body.on_body_thread()) {
            const bool stop = command == std::string("T\0", 2);
            if (stop) tracking_stopped = true;
            if ((stop && held_sample == 0) || (tracking_stopped && command == "e" && ++samples == held_sample)) {
                landing.block();
                sample_returned_after_claim = abort_claimed.load();
            }
        }
        return false;  // both samples and the abort reach the handset
    });
    auto driver = mk(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, 10s));
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);
    driver->set_park();
    park_body.install(*driver);
    observe.arm();
    driver->park();
    REQUIRE(park_body.parked(clock));
    clock.advance(8s);
    REQUIRE(landing.wait_entered());
    // The tracking stop is written through to the frame at once: the body is held at its verification read.
    if (held_sample == 1) CHECK_FALSE(driver->get_tracking());

    alpacacore::vendor::synscan::seams_for_testing(*driver).wire_turn_wait.set([&] {
        abort_claimed = true;
        landing.release();
    });
    park_body.freeze();
    alpacacore::test::abort_slew_stepping(clock, *driver);
    alpacacore::vendor::synscan::seams_for_testing(*driver).wire_turn_wait.set({});
    REQUIRE(sample_returned_after_claim.load());
    // A T0 that went out before the abort took over does not leave the cache off: AbortSlew restores tracking.
    if (held_sample == 0) CHECK(driver->get_tracking());
    CHECK_FALSE(driver->get_at_park());
    CHECK_FALSE(driver->get_slewing());
    driver->set_connected(false);
}

// A park the client aborted while its verification read was out must not warn that the mount missed the target.
TEST_CASE("SynScan Park - AbortSlew during the target verification leaves no Park warning",
          "[park][synscan][telescope]") {
    using alpacacore::logging::LogLevel;
    std::atomic<int> park_warnings{0};
    const alpacacore::test::CaseLogSink sink(LogLevel::Warn, [&](LogLevel, std::string_view message) {
        if (message.starts_with("Park ended")) ++park_warnings;
    });
    alpacacore::test::FakeTaskClock clock;
    auto handset = make_handset(clock);
    alpacacore::test::FakeMountServer server(handset->responder());
    REQUIRE(server.ok());
    ParkBodyThread park_body;
    alpacacore::test::Latch verification;
    std::atomic<bool> tracking_stopped{false};
    std::atomic<bool> held{false};
    SynScanSendFault observe(EHOSTUNREACH, [&](const std::string& command) {
        if (!park_body.on_body_thread()) return false;
        if (command == std::string("T\0", 2)) tracking_stopped = true;
        if (tracking_stopped && command == "e" && !held.exchange(true)) verification.block();
        return false;
    });
    auto driver = mk(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, 10s));
    const auto wall = std::chrono::system_clock::time_point{std::chrono::seconds(1800000000)};
    alpacacore::vendor::synscan::set_sidereal_wall_clock_for_testing(*driver, [wall] { return wall; });
    driver->set_park();
    move_mount_away(clock, *driver, *handset);
    handset->no_motion.store(true);  // the mount stays 3 h from the park position, so the check would warn
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);
    park_body.install(*driver);
    observe.arm();
    driver->park();
    REQUIRE(park_body.parked(clock));
    clock.advance(8s);
    REQUIRE(verification.wait_entered());
    alpacacore::vendor::synscan::seams_for_testing(*driver).wire_turn_wait.set([&] { verification.release(); });
    alpacacore::test::call_stepping(clock, [&] { driver->abort_slew(); });
    alpacacore::vendor::synscan::seams_for_testing(*driver).wire_turn_wait.set({});
    driver->set_connected(false);  // join the park body before counting its warnings
    CHECK(park_warnings.load() == 0);
}

TEST_CASE("SynScan Park - AbortSlew takes over a failed park before its stop or during verification",
          "[park][synscan][send-fault]") {
    // DuringLastSample holds the third status read, the one that would complete the verification.
    enum class Takeover { BeforeStop, DuringStop, DuringVerification, DuringLastSample };
    const auto takeover =
        GENERATE(Takeover::BeforeStop, Takeover::DuringStop, Takeover::DuringVerification, Takeover::DuringLastSample);
    const bool during_verification = takeover == Takeover::DuringVerification || takeover == Takeover::DuringLastSample;
    std::atomic<int> status_reads{0};
    alpacacore::test::FakeTaskClock clock;
    auto handset = make_handset(clock);
    alpacacore::test::FakeMountServer server(handset->responder());
    REQUIRE(server.ok());
    ParkBodyThread park_body;
    alpacacore::test::Latch stop_stage;
    std::atomic<bool> failed_tracking_stop{false};
    std::atomic<bool> abort_claimed{false};
    std::atomic<int> park_cancels{0};
    std::atomic<bool> stale_park_error{false};
    std::atomic<bool> park_failure_logged{false};
    const alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Warn,
                                             [&](alpacacore::logging::LogLevel, std::string_view message) {
                                                 if (message.starts_with("stop after park failure failed:")) {
                                                     stale_park_error.store(true);
                                                 }
                                                 // The park's own failure, which the abort that took over must not
                                                 // record.
                                                 if (message.starts_with("Park: stopping tracking failed")) {
                                                     park_failure_logged.store(true);
                                                 }
                                             });
    SynScanSendFault fault(EHOSTUNREACH, [&](const std::string& command) {
        if (!park_body.on_body_thread()) return false;
        if (command == std::string("T\0", 2)) {
            failed_tracking_stop = true;
            return true;
        }
        if (command == "M") {
            ++park_cancels;
            if (takeover == Takeover::DuringStop) {
                stop_stage.block();
                return true;  // this stop reports a send error after AbortSlew takes ownership
            }
        }
        if (during_verification && park_cancels.load() && command == "L" &&
            ++status_reads == (takeover == Takeover::DuringLastSample ? 3 : 1)) {
            stop_stage.block();
        }
        return false;
    });
    auto driver = mk(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, 10s));
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);
    driver->set_park();
    park_body.install(*driver);
    alpacacore::vendor::synscan::seams_for_testing(*driver).wire_turn_wait.set([&] {
        if (!failed_tracking_stop) return;
        if (park_body.on_body_thread()) {
            if (takeover == Takeover::BeforeStop) stop_stage.block();
        } else {
            abort_claimed = true;
            stop_stage.release();
        }
    });
    fault.arm();
    driver->park();
    REQUIRE(park_body.parked(clock));
    clock.advance(8s);
    if (during_verification) {
        REQUIRE(wait_until([&] { return park_cancels.load() > 0; }, 5s));
        REQUIRE(park_body.parked(clock));
        if (takeover == Takeover::DuringLastSample) {
            // Samples every 250 ms: the first records the position, the third is 500 ms on and verifies it.
            REQUIRE(wait_until(
                [&] {
                    if (status_reads.load() >= 3) return true;
                    if (park_body.parked(clock)) {
                        clock.advance(250ms);
                        clock.wait_for_woken_settled(2s);
                    }
                    return status_reads.load() >= 3;
                },
                10s));
        } else {
            clock.advance(1s);  // the stop verifier waits for the next motor sample
        }
    }
    REQUIRE(stop_stage.wait_entered());
    park_body.freeze();
    alpacacore::test::abort_slew_stepping(clock, *driver);
    alpacacore::vendor::synscan::seams_for_testing(*driver).wire_turn_wait.set({});
    CHECK(abort_claimed.load());
    REQUIRE(park_body.finish(clock));
    CHECK(park_cancels.load() == (takeover == Takeover::BeforeStop ? 0 : 1));
    CHECK_FALSE(stale_park_error.load());
    CHECK_FALSE(park_failure_logged.load());
    CHECK_FALSE(driver->get_at_park());
    CHECK_FALSE(driver->get_slewing());
    driver->set_connected(false);
}

// #1105: the park GOTO runs no landing refinement, so the handset's far miss gets one repeat GOTO here.
TEST_CASE("SynScan - a park GOTO the handset ends 49 arcmin off is repeated once and parks", "[park][synscan]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    ParkBodyThread park_body;
    auto driver = mk(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    const auto wall = std::chrono::system_clock::time_point{std::chrono::seconds(1800000000)};
    alpacacore::vendor::synscan::set_sidereal_wall_clock_for_testing(*driver, [wall] { return wall; });
    driver->set_park();
    move_mount_away(clock, *driver, *st);
    st->miss_gotos.store(1);
    park_body.install(*driver);
    driver->park();
    REQUIRE(park_body.finish(clock));
    CHECK(driver->get_at_park());
    CHECK(st->goto_count.load() == 2);
    driver->set_connected(false);
}

TEST_CASE("SynScan - a park that misses by 49 arcmin twice fails", "[park][synscan]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    ParkBodyThread park_body;
    auto driver = mk(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    const auto wall = std::chrono::system_clock::time_point{std::chrono::seconds(1800000000)};
    alpacacore::vendor::synscan::set_sidereal_wall_clock_for_testing(*driver, [wall] { return wall; });
    driver->set_park();
    move_mount_away(clock, *driver, *st);
    st->miss_gotos.store(2);
    park_body.install(*driver);
    driver->park();
    REQUIRE(park_body.finish(clock));
    alpacacore::test::require_alpaca_error([&] { (void)driver->get_slewing(); },
                                           alpacacore::AlpacaError::DriverException);
    CHECK_FALSE(driver->get_at_park());
    CHECK(st->goto_count.load() == 2);
    driver->set_connected(false);
}

// #3158: the double miss with the handset slow to answer each GOTO, as a loaded host makes the Park body slow. The
// paused poll still waits on the clock but no longer queues behind the body on the link, so a wait that counts any
// waiter steps virtual time while the body is still on the wire. The wait steps only while the body waits on the clock.
TEST_CASE("SynScan - a park that misses by 49 arcmin twice fails with each GOTO reply delayed", "[park][synscan]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    st->before_reply = [](const std::string& command) {
        // Real time: the reply is late on the wire, which no virtual clock step can hurry.
        if (!command.empty() && (command[0] == 'r' || command[0] == 'R')) std::this_thread::sleep_for(200ms);
    };
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    ParkBodyThread park_body;
    auto driver = mk(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    const auto wall = std::chrono::system_clock::time_point{std::chrono::seconds(1800000000)};
    alpacacore::vendor::synscan::set_sidereal_wall_clock_for_testing(*driver, [wall] { return wall; });
    driver->set_park();
    move_mount_away(clock, *driver, *st);
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);
    st->miss_gotos.store(2);
    park_body.install(*driver);
    driver->park();
    REQUIRE(park_body.finish(clock));
    alpacacore::test::require_alpaca_error([&] { (void)driver->get_slewing(); },
                                           alpacacore::AlpacaError::DriverException);
    CHECK_FALSE(driver->get_at_park());
    CHECK(st->goto_count.load() == 2);
    driver->set_connected(false);
}

TEST_CASE("SynScan Park - overtaking an alt-az GOTO before its wire turn or during its reply",
          "[park][synscan][telescope]") {
    const bool before_send = GENERATE(false, true);
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::Latch dispatch;
    std::atomic<bool> park_queued{false};
    std::atomic<bool> response_held{false};
    auto handset = make_handset(clock);
    handset->model_id = 128;  // AZ GOTO
    handset->before_reply = [&](const std::string& command) {
        if (!before_send && !command.empty() && (command[0] == 'b' || command[0] == 'B')) {
            response_held = true;
            dispatch.block();
        }
    };
    alpacacore::test::FakeMountServer server(handset->responder());
    REQUIRE(server.ok());
    auto driver = mk(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, 10s));
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);
    driver->set_park();
    alpacacore::vendor::synscan::seams_for_testing(*driver).wire_turn_wait.set([&] {
        if (!park_queued.exchange(true)) {
            if (before_send) dispatch.block();
        } else {
            dispatch.release();  // AbortSlew has claimed the operation
        }
    });
    driver->park();
    REQUIRE(dispatch.wait_entered());
    alpacacore::test::abort_slew_stepping(clock, *driver);
    alpacacore::vendor::synscan::seams_for_testing(*driver).wire_turn_wait.set({});
    CHECK_FALSE(driver->get_at_park());
    CHECK_FALSE(driver->get_slewing());
    CHECK(response_held.load() == !before_send);
    driver->set_connected(false);  // join the replaced worker before counting all its writes
    CHECK(handset->goto_count.load() == (before_send ? 0 : 1));
    CHECK(handset->command_count('M') == 1);
}

// An equatorial Park whose GOTO turn comes after AbortSlew claimed the slot sends no GOTO.
TEST_CASE("SynScan Park - an equatorial park overtaken before its wire turn sends no GOTO",
          "[park][synscan][telescope]") {
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::Latch dispatch;
    std::atomic<bool> park_queued{false};
    auto handset = make_handset(clock);
    alpacacore::test::FakeMountServer server(handset->responder());
    REQUIRE(server.ok());
    auto driver = mk(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, 10s));
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);
    driver->set_park();
    alpacacore::vendor::synscan::seams_for_testing(*driver).wire_turn_wait.set([&] {
        if (!park_queued.exchange(true)) {
            dispatch.block();
        } else {
            dispatch.release();  // AbortSlew has claimed the operation
        }
    });
    driver->park();
    REQUIRE(dispatch.wait_entered());
    alpacacore::test::abort_slew_stepping(clock, *driver);
    alpacacore::vendor::synscan::seams_for_testing(*driver).wire_turn_wait.set({});
    CHECK_FALSE(driver->get_at_park());
    CHECK_FALSE(driver->get_slewing());
    driver->set_connected(false);  // join the replaced worker before counting all its writes
    CHECK(handset->goto_count.load() == 0);
    CHECK(handset->command_count('M') == 1);
}

// The tracking stop is the park body's second wire turn: when AbortSlew claimed the slot while the body waited for it,
// no T0 goes out.
TEST_CASE("SynScan Park - a park overtaken before its tracking stop sends no T0", "[park][synscan][telescope]") {
    alpacacore::test::FakeTaskClock clock;
    auto handset = make_handset(clock);
    alpacacore::test::FakeMountServer server(handset->responder());
    REQUIRE(server.ok());
    ParkBodyThread park_body;
    alpacacore::test::Latch stop_turn;
    std::atomic<int> body_turns{0};
    auto driver = mk(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, 10s));
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);
    driver->set_park();
    park_body.install(*driver);
    alpacacore::vendor::synscan::seams_for_testing(*driver).wire_turn_wait.set([&] {
        if (park_body.on_body_thread()) {
            if (++body_turns == 2) stop_turn.block();
        } else {
            stop_turn.release();  // AbortSlew has claimed the operation
        }
    });
    driver->park();
    REQUIRE(park_body.parked(clock));
    clock.advance(8s);
    REQUIRE(stop_turn.wait_entered());
    alpacacore::test::call_stepping(clock, [&] { driver->abort_slew(); });
    alpacacore::vendor::synscan::seams_for_testing(*driver).wire_turn_wait.set({});
    driver->set_connected(false);  // join the park body before counting all its writes
    const auto sent = handset->command_snapshot();
    CHECK(std::count(sent.begin(), sent.end(), std::string("T\0", 2)) == 0);
}

// An AZ GOTO mount parks in alt/az: the check compares the alt/az reply with the saved azimuth and altitude.
TEST_CASE("SynScan - an alt-az park the mount does not reach fails and one it reaches parks", "[park][synscan]") {
    for (const bool moves : {false, true}) {
        alpacacore::test::FakeTaskClock clock;
        auto st = make_handset(clock);
        st->model_id.store(128);  // AZ GOTO
        st->set_position("40000000,20000000#");
        alpacacore::test::FakeMountServer server(st->responder());
        REQUIRE(server.ok());
        ParkBodyThread park_body;
        auto driver = mk(server.port(), clock);
        REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
        driver->set_park();  // az 90, alt 45
        st->set_position("00000000,00000000#");
        st->no_motion.store(!moves);
        park_body.install(*driver);
        driver->park();
        REQUIRE(park_body.finish(clock));
        if (moves) {
            CHECK(driver->get_at_park());
            CHECK_FALSE(driver->get_at_home());
        } else {
            alpacacore::test::require_alpaca_error([&] { (void)driver->get_slewing(); },
                                                   alpacacore::AlpacaError::DriverException);
            CHECK_FALSE(driver->get_at_park());
        }
        driver->set_connected(false);
    }
}

// The 8 s start hold of an alt-az Park runs from its GOTO, not from the Park call: a body that starts late sends its
// GOTO into a window armed afresh, and a stopped status from a handset that never reports the GOTO is not its landing
// until 8 s after that GOTO (#3330).
TEST_CASE("SynScan Park - an alt-az park body that starts late holds Slewing for 8 s from its GOTO",
          "[park][synscan][telescope]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    st->model_id.store(128);  // AZ GOTO
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = mk(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, 10s));
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);
    driver->set_park();
    st->no_motion.store(true);
    std::promise<void> may_start;
    const std::shared_future<void> start = may_start.get_future().share();
    std::atomic<std::thread::id> body{};
    alpacacore::vendor::synscan::seams_for_testing(*driver).slew_spawn.set([&](std::function<void()> fn) {
        return std::thread([&, fn = std::move(fn)] {
            body = std::this_thread::get_id();
            start.wait();
            fn();
        });
    });
    driver->park();
    clock.advance(6s);
    may_start.set_value();
    REQUIRE(wait_until([&] { return st->goto_count.load() == 1; }, 5s));
    const int polls = st->slew_status_polls.load();
    for (int i = 0; i < 28; ++i) {  // 7 s after the GOTO, inside its 8 s window
        if (clock.wait_for_waiter_thread(body.load(), 200ms)) {
            clock.advance(250ms);
            clock.wait_for_woken_settled(2s);
        }
    }
    CHECK(st->slew_status_polls.load() > polls);  // the handset is asked from the first poll
    CHECK_FALSE(driver->get_at_park());
    REQUIRE(advance_until(clock, [&] { return alpacacore::test::park_done(*driver); }));
    CHECK(driver->get_at_park());
    driver->set_connected(false);
}

// The repeat is judged against how far the Park started from its target: 49 arcmin of azimuth is a miss the one repeat
// corrects when the mount traveled 90 degrees, and an alt-az Park measures that distance in alt/az.
TEST_CASE("SynScan - an alt-az park GOTO the handset ends 49 arcmin off in azimuth is repeated once and parks",
          "[park][synscan]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    st->model_id.store(128);  // AZ GOTO
    st->set_position("40000000,20000000#");
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = mk(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    driver->set_park();  // az 90, alt 45
    st->set_position("00000000,00000000#");
    REQUIRE(advance_until(clock, [&] { return std::abs(driver->get_altitude()) < 0.01; }));  // the poll read it
    st->miss_gotos.store(1);
    driver->park();
    REQUIRE(advance_until(clock, [&] { return alpacacore::test::park_done(*driver); }));
    CHECK(driver->get_at_park());
    CHECK(st->goto_count.load() == 2);
    driver->set_connected(false);
}

// The handset fake uses the same counts for equatorial and horizontal reads. A Sync moves the
// reported start from 0 to 4.21875 degrees. A 49 arcmin miss is within a quarter of the old
// distance to 5.625 degrees, so the old start would permit a repeat. With no read since the Sync the
// Park has no start at all and does not repeat.
TEST_CASE("SynScan - an alt-az Park after Sync cannot repeat from the old position",
          "[park][synscan][goto-safety][4224]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    st->model_id.store(128);
    st->set_position("04000000,00000000#");
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    ParkBodyThread body;
    auto driver = mk(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    driver->set_park();
    st->set_position("00000000,00000000#");
    REQUIRE(advance_until(clock, [&] { return std::abs(driver->get_azimuth()) < 0.01; }));
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);
    const bool fresh = GENERATE(false, true);
    driver->sync_to_coordinates(4.21875 / 15.0, 0.0);
    st->set_position("03000000,00000000#");
    CHECK(std::abs(driver->get_azimuth()) < 0.01);  // getters keep the last sample between polls
    if (fresh) {
        // A full read after a second Sync back to zero establishes a legitimate start again.
        driver->sync_to_coordinates(0.0, 0.0);
        st->set_position("00000000,00000000#");
        alpacacore::vendor::synscan::poll_status_now_for_testing(*driver);
    }
    st->miss_gotos.store(1);
    body.install(*driver);
    driver->park();
    REQUIRE(body.finish(clock));
    CHECK(st->goto_count.load() == (fresh ? 2 : 1));
    CHECK(driver->get_at_park() == fresh);
    if (!fresh) {
        const auto [code, message] = alpacacore::test::thrown_by([&] { driver->get_slewing(); });
        CHECK(code == alpacacore::AlpacaError::DriverException);
        CHECK(message.find("not repeated") != std::string::npos);
    }
    driver->set_connected(false);
}

// A repeat that is refused when the mount covered less than three quarters of the way: the miss is judged against the
// distance from the Park's start to its target, with RA in degrees on both sides.
TEST_CASE("SynScan - a park GOTO that stops 0.5 degrees short of 1.5 is not repeated", "[park][synscan][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    st->no_location.store(true);
    st->set_position("40000000,0E38E38E#");  // RA 6 h, Dec 20 degrees; no site, so the park target stays RA/Dec
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = mk(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    driver->set_park();
    st->set_position("41111111,0E38E38E#");  // 1.5 degrees of RA east of the park position
    REQUIRE(advance_until(clock, [&] { return std::abs(driver->get_right_ascension() - 6.1) < 0.01; }));
    st->goto_fraction.store(2.0 / 3.0);
    driver->park();
    REQUIRE(advance_until(clock, [&] { return alpacacore::test::park_done(*driver); }));
    try {
        static_cast<void>(driver->get_slewing());
        FAIL("Slewing must raise the failed Park");
    } catch (const alpacacore::AlpacaException& ex) {
        CHECK(ex.error_code() == alpacacore::AlpacaError::DriverException);
        CHECK(std::string(ex.what()).find("not repeated") != std::string::npos);
    }
    CHECK_FALSE(driver->get_at_park());
    CHECK(st->goto_count.load() == 1);
    driver->set_connected(false);
}

// The repeat also needs the first axis within 1 degree and the second within 10 arcmin of the target, and the landing
// short of a quarter of the way. Each scenario breaks one of those with the others satisfied.
TEST_CASE("SynScan - an equatorial park GOTO that ends outside the repeat shape is not repeated",
          "[park][synscan][goto-safety]") {
    struct Scenario {
        const char* start;
        double ra_hours;
        double dec_degrees;
        bool no_motion;  // the mount stays at the start: the landed miss equals the start's
        double goto_fraction;
    };
    // RA 6 h Dec 20 is the park position; no site, so the park target stays RA/Dec.
    const auto scenario = GENERATE(Scenario{"405B05B0,0E38E38E#", 6.0333, 20.0, true, 1.0},  // 0.5 degrees of RA
                                   Scenario{"40000000,238E38E3#", 6.0, 50.0, false, 0.9});   // 3 degrees of Dec
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    st->no_location.store(true);
    st->set_position("40000000,0E38E38E#");
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = mk(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    driver->set_park();
    st->set_position(scenario.start);
    REQUIRE(advance_until(clock, [&] {
        return std::abs(driver->get_right_ascension() - scenario.ra_hours) < 0.01 &&
               std::abs(driver->get_declination() - scenario.dec_degrees) < 0.01;
    }));
    st->no_motion.store(scenario.no_motion);
    st->goto_fraction.store(scenario.goto_fraction);
    driver->park();
    REQUIRE(advance_until(clock, [&] { return alpacacore::test::park_done(*driver); }));
    try {
        static_cast<void>(driver->get_slewing());
        FAIL("Slewing must raise the failed Park");
    } catch (const alpacacore::AlpacaException& ex) {
        CHECK(ex.error_code() == alpacacore::AlpacaError::DriverException);
        CHECK(std::string(ex.what()).find("not repeated") != std::string::npos);
    }
    CHECK_FALSE(driver->get_at_park());
    CHECK(st->goto_count.load() == 1);
    driver->set_connected(false);
}

// The repeat is measured against the park position's own Dec: a Park at Dec 20 that ends 49 arcmin off in RA repeats.
TEST_CASE("SynScan - an equatorial park GOTO 49 arcmin off at a non-zero Dec is repeated once and parks",
          "[park][synscan]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    st->no_location.store(true);
    st->set_position("40000000,0E38E38E#");  // RA 6 h, Dec 20 degrees
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = mk(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    driver->set_park();
    st->set_position("20000000,0E38E38E#");  // 3 h of RA west
    REQUIRE(advance_until(clock, [&] { return std::abs(driver->get_right_ascension() - 3.0) < 0.01; }));
    st->miss_gotos.store(1);
    driver->park();
    REQUIRE(advance_until(clock, [&] { return alpacacore::test::park_done(*driver); }));
    CHECK(driver->get_at_park());
    CHECK(st->goto_count.load() == 2);
    driver->set_connected(false);
}

// The alt-az twin: the first axis (azimuth) within 1 degree and the second (altitude) within 10 arcmin.
TEST_CASE("SynScan - an alt-az park GOTO that stops 3 or 4 degrees short on one axis is not repeated",
          "[park][synscan][goto-safety]") {
    struct Scenario {
        const char* start;
        double az_degrees;
        double alt_degrees;
    };
    // Park is az 90, alt 45; the GOTO stops at 90% of the way: 4 degrees of azimuth or 3 degrees of altitude short.
    const auto scenario =
        GENERATE(Scenario{"238E38E3,20000000#", 50.0, 45.0}, Scenario{"40000000,0AAAAAAA#", 90.0, 15.0});
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    st->model_id.store(128);  // AZ GOTO
    st->set_position("40000000,20000000#");
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    ParkBodyThread park_body;
    auto driver = mk(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    driver->set_park();
    st->set_position(scenario.start);
    REQUIRE(advance_until(clock, [&] {
        return std::abs(driver->get_azimuth() - scenario.az_degrees) < 0.01 &&
               std::abs(driver->get_altitude() - scenario.alt_degrees) < 0.01;
    }));
    st->goto_fraction.store(0.9);
    park_body.install(*driver);
    driver->park();
    REQUIRE(park_body.finish(clock));
    try {
        static_cast<void>(driver->get_slewing());
        FAIL("Slewing must raise the failed Park");
    } catch (const alpacacore::AlpacaException& ex) {
        CHECK(ex.error_code() == alpacacore::AlpacaError::DriverException);
        CHECK(std::string(ex.what()).find("not repeated") != std::string::npos);
    }
    CHECK_FALSE(driver->get_at_park());
    CHECK(st->goto_count.load() == 1);
    driver->set_connected(false);
}

// A park azimuth of 359.8 degrees that the handset overshoots to 0.6 degrees is 0.8 degrees off, not 359.
TEST_CASE("SynScan - an alt-az park GOTO that ends 49 arcmin off across the north seam is repeated once and parks",
          "[park][synscan]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    st->model_id.store(128);                 // AZ GOTO
    st->set_position("FFDB9753,20000000#");  // az 359.8, alt 45
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = mk(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    driver->set_park();
    st->set_position("80000000,20000000#");  // az 180
    REQUIRE(advance_until(clock, [&] { return std::abs(driver->get_azimuth() - 180.0) < 0.01; }));
    st->miss_gotos.store(1);
    driver->park();
    REQUIRE(advance_until(clock, [&] { return alpacacore::test::park_done(*driver); }));
    CHECK(driver->get_at_park());
    CHECK(st->goto_count.load() == 2);
    driver->set_connected(false);
}

// The mount never reports its alt/az after the GOTO, so no miss was measured: the one repeat is still allowed from a
// start that sat on the target.
TEST_CASE("SynScan - an alt-az park whose alt/az read fails after the GOTO is repeated once", "[park][synscan]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    st->model_id.store(128);  // AZ GOTO
    st->set_position("40000000,20000000#");
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = mk(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    driver->set_park();  // az 90, alt 45; the mount is already there
    st->silent_altaz.store(true);
    driver->park();
    REQUIRE(advance_until(clock, [&] { return alpacacore::test::park_done(*driver); }));
    alpacacore::test::require_alpaca_error([&] { (void)driver->get_slewing(); },
                                           alpacacore::AlpacaError::DriverException);
    CHECK_FALSE(driver->get_at_park());
    CHECK(st->goto_count.load() == 2);
    driver->set_connected(false);
}

TEST_CASE("SynScan - a park whose position check cannot read the mount fails without a repeat GOTO",
          "[park][synscan]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    ParkBodyThread park_body;
    auto driver = mk(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    driver->set_park();
    st->silent_position.store(true);
    park_body.install(*driver);
    driver->park();
    REQUIRE(park_body.finish(clock));
    alpacacore::test::require_alpaca_error([&] { (void)driver->get_slewing(); },
                                           alpacacore::AlpacaError::DriverException);
    // Whether the three unread positions have latched the link fault yet is timing: AtPark is false, or the fault.
    try {
        const bool at_park = driver->get_at_park();  // a CHECK around the call would record the throw as a failure
        CHECK_FALSE(at_park);
    } catch (const alpacacore::AlpacaException& ex) {
        CHECK(ex.error_code() == alpacacore::AlpacaError::DriverException);
    }
    CHECK(st->goto_count.load() == 1);
    driver->set_connected(false);
}

TEST_CASE("SynScan - Park completes with both positions unknown when its final read fails", "[park][synscan]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    ParkBodyThread park_body;
    int position_reads = 0;
    bool tracking_stopped = false;
    SynScanSendFault final_read(EHOSTUNREACH, [&](const std::string& command) {
        // After stopping tracking the Park body reads twice: first to verify arrival, then to publish the final frame.
        if (!park_body.on_body_thread()) return false;
        if (command.size() == 2 && command.front() == 'T' && command.back() == 0) tracking_stopped = true;
        return tracking_stopped && (command == "e" || command == "E") && ++position_reads == 2;
    });
    auto driver = mk(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, 10s));
    driver->set_park();
    REQUIRE_NOTHROW(driver->get_right_ascension());
    REQUIRE_NOTHROW(driver->get_altitude());
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);
    park_body.install(*driver);
    final_read.arm();
    driver->park();
    for (int step = 0; step < 120 && !driver->get_at_park(); ++step) {
        REQUIRE(park_body.parked(clock));
        clock.advance(250ms);
        REQUIRE(clock.wait_for_woken_settled(5s));
    }
    REQUIRE(driver->get_at_park());
    CHECK_FALSE(driver->get_slewing());
    CHECK(final_read.failed() == 1);
    CHECK_THROWS_WITH(driver->get_right_ascension(), "SynScan mount position is not available: the last read failed");
    CHECK_THROWS_WITH(driver->get_altitude(), "SynScan mount alt/az is not available: the last read failed");
    driver->set_connected(false);
}

// #2763: a park GOTO the handset refused (acknowledged, the mount never moved) or that a limit stopped half way is
// never repeated: the park fails and Slewing raises.
TEST_CASE("SynScan - a park GOTO the mount never moves for, or a limit stops half way, is not repeated",
          "[park][synscan][goto-safety]") {
    for (const bool refused : {true, false}) {
        alpacacore::test::FakeTaskClock clock;
        auto st = make_handset(clock);
        alpacacore::test::FakeMountServer server(st->responder());
        REQUIRE(server.ok());
        ParkBodyThread park_body;
        auto driver = mk(server.port(), clock);
        REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
        const auto wall = std::chrono::system_clock::time_point{std::chrono::seconds(1800000000)};
        alpacacore::vendor::synscan::set_sidereal_wall_clock_for_testing(*driver, [wall] { return wall; });
        driver->set_park();
        move_mount_away(clock, *driver, *st);
        if (refused) {
            st->no_motion.store(true);
        } else {
            st->goto_fraction.store(0.5);
        }
        park_body.install(*driver);
        driver->park();
        REQUIRE(park_body.finish(clock));
        try {
            static_cast<void>(driver->get_slewing());
            FAIL("Slewing must raise the failed Park");
        } catch (const alpacacore::AlpacaException& ex) {
            CHECK(ex.error_code() == alpacacore::AlpacaError::DriverException);
            CHECK(std::string(ex.what()).find("not repeated") != std::string::npos);
        }
        CHECK_FALSE(driver->get_at_park());
        CHECK(st->goto_count.load() == 1);  // the ledger: one GOTO, no repeat
        CHECK(st->goto_snapshot().size() == 1);
        // The position: where the mount was held, or half way from there to the park position (RA 3 h -> 0 h).
        const double ra = driver->get_right_ascension();
        CHECK(std::abs(ra - (refused ? 3.0 : 1.5)) < 0.01);
        driver->set_connected(false);
    }
}

// #2763: a park GOTO a limit stops in the last quarter (90% of 45 degrees: 4.5 degrees short, far beyond the 1 degree
// cap of the #1105 shape) is not repeated either.
TEST_CASE("SynScan - a park GOTO a limit stops in the last quarter is not repeated", "[park][synscan][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    ParkBodyThread park_body;
    auto driver = mk(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    const auto wall = std::chrono::system_clock::time_point{std::chrono::seconds(1800000000)};
    alpacacore::vendor::synscan::set_sidereal_wall_clock_for_testing(*driver, [wall] { return wall; });
    driver->set_park();
    move_mount_away(clock, *driver, *st);
    st->goto_fraction.store(0.9);
    park_body.install(*driver);
    driver->park();
    REQUIRE(park_body.finish(clock));
    try {
        static_cast<void>(driver->get_slewing());
        FAIL("Slewing must raise the failed Park");
    } catch (const alpacacore::AlpacaException& ex) {
        CHECK(ex.error_code() == alpacacore::AlpacaError::DriverException);
        CHECK(std::string(ex.what()).find("not repeated") != std::string::npos);
    }
    CHECK_FALSE(driver->get_at_park());
    CHECK(st->goto_count.load() == 1);  // the ledger: one GOTO, no repeat
    CHECK(st->goto_snapshot().size() == 1);
    CHECK(std::abs(driver->get_right_ascension() - 0.3) < 0.01);  // 3 h -> 0 h, stopped at 90%
    driver->set_connected(false);
}

// SetPark without a site saves the RA and Dec it read, and Park goes there whatever the mount did since.
TEST_CASE("SynScan SetPark - a saved RA and Dec stay put when the mount moves before Park",
          "[synscan][telescope][park]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    st->no_location.store(true);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = mk(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    st->set_position("40000000,10000000#");  // RA 6 h, Dec 22.5 degrees
    driver->set_park();
    st->set_position("20000000,08000000#");  // moved on: RA 3 h, Dec 11.25 degrees
    driver->park();
    REQUIRE(wait_until([&] { return st->goto_count.load() > 0; }, 5s));

    const auto gotos = st->goto_snapshot();
    REQUIRE(gotos.size() == 1);
    INFO("Park GOTO: " << gotos.front());
    CHECK(gotos.front().substr(gotos.front().find(',')) == ",10000000");
    CHECK(goto_ra_hours(gotos.front()) == Catch::Approx(6.0).margin(0.001));
    driver->set_connected(false);
}

// The position SetPark saves is the handset's, not the last status poll's.
TEST_CASE("SynScan SetPark - an Alt-Az mount moved since the last poll parks where SetPark read it",
          "[synscan][telescope][park]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    st->model_id.store(128);  // AZ GOTO
    st->set_position("40000000,20000000#");
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = mk(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);

    st->set_position("60000000,10000000#");
    driver->set_park();
    st->set_position("00000000,00000000#");
    driver->park();
    REQUIRE(wait_until([&] { return st->goto_count.load() > 0; }, 5s));

    const auto gotos = st->goto_snapshot();
    REQUIRE(gotos.size() == 1);
    INFO("Alt-Az Park GOTO: " << gotos.front());
    CHECK((gotos.front() == "b60000000,10000000" || gotos.front() == "B6000,1000"));
    driver->set_connected(false);
}

// #3921: a SetPark during a slew stored a passing position. Refused, it leaves Park its default (Az 0, Alt 0, #3204).
TEST_CASE("SynScan SetPark - an Alt-Az SetPark during a slew is refused and stores nothing",
          "[synscan][telescope][park]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    st->model_id.store(128);  // AZ GOTO
    st->set_position("40000000,20000000#");
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = mk(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);
    st->goto_never_ends.store(true);
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(5.5, 20.0));
    REQUIRE(wait_until([&] { return st->goto_seen.load(); }, 5s));

    st->set_position("60000000,10000000#");  // the mount has moved on from the frame the poll holds
    alpacacore::test::require_alpaca_error([&] { driver->set_park(); }, alpacacore::AlpacaError::InvalidOperation);
    alpacacore::test::call_stepping(clock, [&] { driver->abort_slew(); });
    st->set_position("00000000,00000000#");
    driver->park();
    REQUIRE(wait_until([&] { return st->goto_count.load() > 1; }, 5s));

    const auto gotos = st->goto_snapshot();
    INFO("Alt-Az Park GOTO: " << gotos.back());
    CHECK((gotos.back() == "b00000000,00000000" || gotos.back() == "B0000,0000"));
    driver->set_connected(false);
}

// A handset position outside the Dec range is saved as read, and Park refuses it before any GOTO goes out.
TEST_CASE("SynScan Park - a saved Dec beyond the poles is refused without a GOTO", "[synscan][telescope][park]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    st->no_location.store(true);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = mk(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    st->set_position("40000000,55555555#");  // Dec +120 degrees
    driver->set_park();
    driver->park();
    REQUIRE(advance_until(clock, [&] { return alpacacore::test::park_done(*driver); }));

    std::string message;
    try {
        static_cast<void>(driver->get_slewing());
        FAIL("Slewing must raise the refused Park");
    } catch (const alpacacore::AlpacaException& ex) {
        message = ex.what();
    }
    CHECK(message.find("Declination") != std::string::npos);
    CHECK(st->goto_count.load() == 0);
    CHECK_FALSE(driver->get_at_park());
    driver->set_connected(false);
}

// The failure of an earlier operation is cleared by the next GOTO, the blocking SlewToCoordinates included
// (open-astro#575).
TEST_CASE("SynScan SlewToCoordinates - a blocking slew clears the error an earlier Park left",
          "[synscan][telescope][async]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    ParkBodyThread park_body;
    auto driver = mk(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);
    park_body.install(*driver);
    const auto wall = std::chrono::system_clock::time_point{std::chrono::seconds(1800000000)};
    alpacacore::vendor::synscan::set_sidereal_wall_clock_for_testing(*driver, [wall] { return wall; });
    driver->set_park();                      // RA 0, Dec 0
    st->set_position("00000000,0AAAAAAB#");  // Dec +30 deg
    st->no_motion.store(true);               // the park GOTO is acked and the mount never moves: the Park fails
    driver->park();
    REQUIRE(park_body.finish(clock));
    alpacacore::test::require_alpaca_error([&] { static_cast<void>(driver->get_slewing()); },
                                           alpacacore::AlpacaError::DriverException);

    st->no_motion.store(false);
    driver->set_tracking(true);  // the failed Park stopped it, and a slew needs it
    std::atomic<bool> done{false};
    std::atomic<bool> threw{false};
    std::string failure;
    std::atomic<std::thread::id> slewer_id{};
    std::thread slewer([&] {
        slewer_id.store(std::this_thread::get_id());
        try {
            driver->slew_to_coordinates(5.0, 20.0);
        } catch (const std::exception& ex) {
            failure = ex.what();
            threw.store(true);
        }
        done.store(true);
    });
    // Step only while the slewer itself waits on the clock: the paused poll is always parked there, so a bare step can
    // run the virtual time out before the slewer's GOTO exchange is over.
    const bool finished = wait_until([&] {
        if (done.load()) return true;
        if (clock.wait_for_waiter_thread(slewer_id.load(), 10ms)) {
            clock.advance(250ms);
            clock.wait_for_woken_settled(100ms);
        }
        return done.load();
    });
    slewer.join();
    REQUIRE(finished);
    if (threw.load()) {
        FAIL("the blocking slew failed: " << failure);
    }
    bool slewing = true;
    CHECK_NOTHROW(slewing = driver->get_slewing());
    CHECK_FALSE(slewing);
    driver->set_connected(false);
}

// A blocking slew that cannot read the handset's slewing flag keeps the state it last knew (slewing since the GOTO
// went out) instead of reading the silence as arrival.
TEST_CASE("SynScan SlewToCoordinates - a blocking slew keeps waiting while the slewing flag is unreadable",
          "[synscan][telescope][async]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = make_handset(clock);
    st->invalid_slew_status.store(true);
    alpacacore::test::FakeMountServer server(st->responder());
    REQUIRE(server.ok());
    auto driver = mk(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);

    std::atomic<bool> done{false};
    std::atomic<bool> threw{false};
    std::atomic<std::thread::id> slewer_id{};
    std::thread slewer([&] {
        slewer_id.store(std::this_thread::get_id());
        try {
            driver->slew_to_coordinates(5.0, 20.0);
        } catch (const std::exception&) {
            threw.store(true);
        }
        done.store(true);
    });
    // Step only while the slewer itself waits on the clock: the paused poll is always parked there, so a bare step runs
    // the virtual time out while the slewer is still inside a handset exchange, and a slew then left sleeping on the
    // clock is never woken (#3412).
    auto step = [&] {
        if (clock.wait_for_waiter_thread(slewer_id.load(), 10ms)) {
            clock.advance(250ms);
            clock.wait_for_woken_settled(100ms);
        }
    };
    REQUIRE(wait_until([&] { return st->goto_seen.load(); }, 5s));
    const auto began = clock.now();
    const bool held = wait_until([&] {
        step();
        return done.load() || clock.now() - began >= 20s;
    });
    CHECK(held);
    CHECK_FALSE(done.load());  // well past the 8 s start hold

    st->invalid_slew_status.store(false);
    const bool finished = wait_until([&] {
        step();
        return done.load();
    });
    if (!finished) {
        // Fail instead of hanging in the join: the abort ends the wait the clock no longer wakes.
        alpacacore::test::call_stepping(clock, [&] { driver->abort_slew(); });
    }
    slewer.join();
    REQUIRE(finished);
    CHECK_FALSE(threw.load());
    driver->set_connected(false);
}

// The park body is overtaken while the handset answers its GOTO: it leaves the target it never set unset.
TEST_CASE("SynScan Park - an equatorial park overtaken during its GOTO reply leaves the target unset",
          "[park][synscan][telescope]") {
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::Latch dispatch;
    std::atomic<bool> park_queued{false};
    auto handset = make_handset(clock);
    handset->before_reply = [&](const std::string& command) {
        if (!command.empty() && (command[0] == 'r' || command[0] == 'R')) {
            dispatch.block();
        }
    };
    alpacacore::test::FakeMountServer server(handset->responder());
    REQUIRE(server.ok());
    ParkBodyThread park_body;
    auto driver = mk(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, 10s));
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);
    driver->set_park();
    park_body.install(*driver);
    alpacacore::vendor::synscan::seams_for_testing(*driver).wire_turn_wait.set([&] {
        if (park_queued.exchange(true)) {
            dispatch.release();  // AbortSlew has claimed the operation
        }
    });
    driver->park();
    REQUIRE(dispatch.wait_entered());
    alpacacore::test::call_stepping(clock, [&] { driver->abort_slew(); });
    alpacacore::vendor::synscan::seams_for_testing(*driver).wire_turn_wait.set({});
    REQUIRE(park_body.finish(clock));
    alpacacore::test::require_alpaca_error([&] { static_cast<void>(driver->get_target_right_ascension()); },
                                           alpacacore::AlpacaError::InvalidOperation);
    alpacacore::test::require_alpaca_error([&] { static_cast<void>(driver->get_target_declination()); },
                                           alpacacore::AlpacaError::InvalidOperation);
    driver->set_connected(false);
}
