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

// Issue #3149: cases that pin iOptron telescope behaviour a Mull run left unchecked, in
// ioptron_telescope_driver.cpp from PulseGuide's RA baseline to the stop check's Tracking restore: the GOTO
// initiators and their targets, the Sync offsets and bound, the link-loss messages, the frame's write-through, the
// synchronous GOTO's landing wait, the zero search, the motion bound stop and the stop check.

#include <alpacacore/telescope_driver.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/link_health.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/vendor/ioptron/ioptron_protocol_wrapper.h>
#include <alpacacore/vendor/ioptron/ioptron_telescope_driver.h>
#include <errno.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <exception>
#include <functional>
#include <future>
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
#include "fake_ioptron_mount.h"
#include "fake_task_clock.h"
#include "send_fault_guard.h"

namespace {

namespace io = alpacacore::vendor::ioptron;
namespace AlpacaError = alpacacore::AlpacaError;
using alpacacore::TelescopeDriver;
using alpacacore::test::advance_polling;
using alpacacore::test::age_past_connect_grace;
using alpacacore::test::FakeIoptronMount;
using alpacacore::test::FakeTaskClock;
using alpacacore::test::require_alpaca_error;
using alpacacore::test::wait_for_ioptron_connect_parked;
using alpacacore::test::wait_until;
using namespace std::chrono_literals;
using IoptronSendFault = alpacacore::test::SendFaultGuard<io::iOptronProtocolWrapper>;

io::ConnectionInfo tcp_endpoint(int port) {
    io::ConnectionInfo info;
    info.type = io::ConnectionType::Network;
    info.host = "127.0.0.1";
    info.tcp_port = port;
    return info;
}

// No configured site and no time sync, so the site is the mount's own (the fake's :GLS# site field).
std::unique_ptr<TelescopeDriver> make_driver(FakeIoptronMount& mount, FakeTaskClock& clock) {
    return io::create_ioptron_telescope_with_site(0, tcp_endpoint(mount.port()), std::nullopt, std::nullopt,
                                                  std::nullopt, /*sync_time_on_connect=*/false, clock);
}

std::unique_ptr<TelescopeDriver> connected_driver(FakeIoptronMount& mount, FakeTaskClock& clock) {
    auto driver = make_driver(mount, clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    wait_for_ioptron_connect_parked(clock);
    return driver;
}

// Holds the async slew body before it takes the operation lock until release() (or destruction), so a case can act
// in the gap between an async initiator returning and its :MS1# going out.
struct HeldSlewBody {
    std::promise<void> released;
    std::shared_future<void> gate = released.get_future().share();
    bool done = false;
    std::function<void()> hook() {
        return [gate = gate] { static_cast<void>(gate.wait_for(std::chrono::seconds(20))); };
    }
    void release() {
        if (!done) released.set_value();
        done = true;
    }
    ~HeldSlewBody() { release(); }
};

std::unique_ptr<TelescopeDriver> held_body_driver(FakeIoptronMount& mount, FakeTaskClock& clock, HeldSlewBody& body,
                                                  std::function<void()> before_handoff_lock = {}) {
    auto driver =
        io::create_ioptron_telescope_with_slew_worker_hook(0, tcp_endpoint(mount.port()), body.hook(), std::nullopt,
                                                           std::nullopt, {}, std::move(before_handoff_lock), clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    wait_for_ioptron_connect_parked(clock);
    return driver;
}

bool contains(const std::string& text, const std::string& part) { return text.find(part) != std::string::npos; }

bool wait_for_goto_dispatch(const FakeIoptronMount& mount, int sent_before = 0) {
    return wait_until([&] { return mount.count(":MS1#") > sent_before; }, 5s);
}

// The RA, in hours, and the Dec, in degrees, of the last ":SRA" / ":Sd" the mount received.
double last_sent_ra_hours(const FakeIoptronMount& mount) {
    const auto sent = mount.commands();
    for (auto it = sent.rbegin(); it != sent.rend(); ++it) {
        if (it->rfind(":SRA", 0) == 0) return std::atoll(it->substr(4, 9).c_str()) / (15.0 * 3600.0 * 100.0);
    }
    return -1.0;
}
double last_sent_dec_degrees(const FakeIoptronMount& mount) {
    const auto sent = mount.commands();
    for (auto it = sent.rbegin(); it != sent.rend(); ++it) {
        if (it->rfind(":Sd", 0) == 0) return std::atoll(it->substr(3, 9).c_str()) / (3600.0 * 100.0);
    }
    return -999.0;
}

// The direction letters of the last pulse-guide command (":ZE", ":ZC", ":ZS" or ":ZQ").
std::string last_pulse(const FakeIoptronMount& mount) {
    const auto sent = mount.commands();
    for (auto it = sent.rbegin(); it != sent.rend(); ++it) {
        if (it->rfind(":Z", 0) == 0) return it->substr(0, 3);
    }
    return {};
}

int pulse_commands(const FakeIoptronMount& mount) { return mount.count(":Z"); }

// Runs `call` (a call that waits on the clock) on its own thread, stepping the clock 500 ms at a time until it
// returns, and returns what it threw.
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

std::string message_of(const std::exception_ptr& error, int* code = nullptr) {
    try {
        if (error) std::rethrow_exception(error);
    } catch (const alpacacore::AlpacaException& ex) {
        if (code) *code = ex.error_code();
        return ex.what();
    } catch (const std::exception& ex) {
        return ex.what();
    }
    return "";
}

// The stored failure Slewing raises, or "" when it answers.
std::string slewing_failure(TelescopeDriver& driver) {
    try {
        static_cast<void>(driver.get_slewing());
    } catch (const alpacacore::AlpacaException& ex) {
        return ex.what();
    }
    return "";
}

// One poll period, repeated until the poll's :GLS# read reaches the fake.
void poll_tick_until_read(FakeTaskClock& clock, FakeIoptronMount& mount) {
    const int before = mount.count(":GLS#");
    for (int attempt = 0; attempt < 100; ++attempt) {
        advance_polling(clock, 250ms);
        if (mount.count(":GLS#") > before) return;
        std::this_thread::sleep_for(10ms);  // real time: the poll thread has yet to park
    }
    FAIL("no poll cycle read :GLS# in 100 poll periods");
}

// Latches the poll's fault: three polls whose reads fail in a row.
void latch_fault(TelescopeDriver& driver, FakeTaskClock& clock, FakeIoptronMount& mount) {
    mount.set_fail_reads(true);
    for (int i = 0; i < 3; ++i) poll_tick_until_read(clock, mount);
    REQUIRE_FALSE(driver.get_link_fault().empty());
}

// Steps the clock 250 ms at a time, letting every woken body settle, until done() or `limit` of virtual time passed.
bool advance_verify_until(FakeTaskClock& clock, const std::function<bool()>& done, std::chrono::seconds limit = 8s) {
    for (auto spent = 0ms; spent <= limit; spent += 250ms) {
        if (done()) return true;
        const auto waits = clock.wait_count();
        clock.advance(250ms);
        static_cast<void>(clock.wait_for_woken_settled(5s));
        static_cast<void>(clock.wait_for_wait_count(waits + 1, 50ms));
    }
    return done();
}

// A spawn seam that runs the body on a thread and notes when it has returned.
std::function<std::thread(std::function<void()>)> noting_spawn(std::shared_ptr<std::atomic<bool>> exited) {
    return [exited](std::function<void()> body) {
        exited->store(false);
        return std::thread([body = std::move(body), exited] {
            body();
            exited->store(true);
        });
    };
}

// The motion bound's body waits the time left to the deadline from when it first reads the clock, so a body that
// starts after a case has begun stepping wakes past the steps (#3149: 7 of 3600 loaded runs sent no deadline stop).
// Notes the body's thread; bound_waits() then returns once it waits on the clock, before the case steps.
std::shared_ptr<std::atomic<std::thread::id>> note_motion_bound(alpacacore::TelescopeDriver& driver) {
    auto id = std::make_shared<std::atomic<std::thread::id>>();
    io::set_motion_bound_watchdog_spawn_for_testing(driver, [id](std::function<void()> body) {
        std::thread thread(std::move(body));
        id->store(thread.get_id());
        return thread;
    });
    return id;
}

bool bound_waits(FakeTaskClock& clock, const std::atomic<std::thread::id>& id) {
    return wait_until([&] { return id.load() != std::thread::id{}; }, 5s) &&
           clock.wait_for_waiter_thread(id.load(), 5s);
}

// Notes the stop check's thread (set_stop_verify_spawn_for_testing), as note_motion_bound() notes the bound's.
std::shared_ptr<std::atomic<std::thread::id>> note_stop_check(alpacacore::TelescopeDriver& driver) {
    auto id = std::make_shared<std::atomic<std::thread::id>>();
    io::set_stop_verify_spawn_for_testing(driver, [id](std::function<void()> body) {
        std::thread thread(std::move(body));
        id->store(thread.get_id());
        return thread;
    });
    return id;
}

// Steps the clock 250 ms at a time, each step only once the stop check waits on it, until `done` or `limit` of clock
// time. advance_verify_until() gives the check 50 ms of real time per step, and under load the check was still reading
// the mount when the steps ran out (#3149: 80 of 1000 loaded runs).
bool advance_check_until(FakeTaskClock& clock, const std::atomic<std::thread::id>& check,
                         const std::function<bool()>& done, std::chrono::seconds limit) {
    if (!wait_until([&] { return done() || check.load() != std::thread::id{}; }, 5s)) return false;
    for (auto spent = 0ms; spent <= limit; spent += 250ms) {
        if (done()) return true;
        if (!clock.wait_for_waiter_thread(check.load(), 5s)) return done();
        clock.advance(250ms);
        static_cast<void>(clock.wait_for_woken_settled(5s));
    }
    return done();
}

constexpr double kJogRate = 16.0 * 15.0 / 3600.0;  // one of the driver's AxisRates, 16x sidereal

std::function<bool(const std::string&)> starts_with(std::string prefix) {
    return [prefix = std::move(prefix)](const std::string& command) { return command.rfind(prefix, 0) == 0; };
}

// ── The synchronous GOTO's landing wait ────────────────────────────────────────────────────────────────────────

// A HEM27 (no GOTO trim) for the landing cases, with the driver built and connected in place.
struct LandingRig {
    explicit LandingRig(double landing_ra_error_arcsec) : mount("0025", landing_ra_error_arcsec) {
        REQUIRE(mount.ok());
        driver = connected_driver(mount, clock);
    }
    ~LandingRig() {
        if (driver && driver->get_connected()) driver->set_connected(false);
    }
    LandingRig(const LandingRig&) = delete;
    LandingRig& operator=(const LandingRig&) = delete;

    FakeIoptronMount mount;
    FakeTaskClock clock;
    std::unique_ptr<TelescopeDriver> driver;
};

struct LandingRun {
    std::exception_ptr error;
    int reads = -1;  // the position reads (:GEP#) of the landing wait, once Slewing read false
};

// Runs SlewToCoordinates(ra, dec) on its own thread with the state poll paused, one 250 ms step of the clock each time
// the wait parks. Past the GOTO's 5 s window one poll is run by hand, so Slewing reads false and the landing wait
// starts reading the position: from then on `before_read(n)` runs before the wait's n-th landing read (0 first), with
// the wait parked. Returns what the call threw and how many landing reads it made.
LandingRun run_landing(LandingRig& rig, double ra, double dec, const std::function<void(int)>& before_read = {}) {
    auto& driver = *rig.driver;
    auto& clock = rig.clock;
    io::set_state_poll_paused_for_testing(driver, true);
    LandingRun run;
    std::atomic<bool> done{false};
    std::exception_ptr error;
    std::thread caller([&] {
        try {
            driver.slew_to_coordinates(ra, dec);
        } catch (...) {
            error = std::current_exception();
        }
        done.store(true);
    });
    const auto began = clock.now();
    const auto real_deadline = std::chrono::steady_clock::now() + 60s;
    bool polled = false;
    int base = 0;
    int next_read = 0;
    while (!done.load() && std::chrono::steady_clock::now() < real_deadline) {
        if (!clock.wait_for_waiter_thread(caller.get_id(), 20ms)) continue;
        if (!polled && clock.now() - began >= 6s) {
            io::poll_state_now_for_testing(driver);
            polled = true;
            base = rig.mount.count(":GEP#");
        }
        if (polled && before_read) before_read(next_read);
        if (polled) ++next_read;
        clock.advance(250ms);
        static_cast<void>(clock.wait_for_woken_settled(5s));
    }
    const bool returned = done.load();
    while (!done.load()) {  // a wait that never ends: release it before failing the case
        clock.advance(1h);
        std::this_thread::sleep_for(5ms);
    }
    caller.join();
    REQUIRE(returned);
    run.error = error;
    if (polled) run.reads = rig.mount.count(":GEP#") - base;
    io::set_state_poll_paused_for_testing(driver, false);
    return run;
}

// An async GOTO the mount never finishes (status 2 until a :Q#), run past its deadline (73 s from RA 0 h, Dec 0 to RA
// 5.5 h, Dec 10 under the fake's south pole site), so the motion bound watchdog stops it.
void run_goto_past_its_deadline(TelescopeDriver& driver, FakeTaskClock& clock, FakeIoptronMount& mount) {
    const int stops = mount.count(":Q#");
    driver.slew_to_coordinates_async(5.5, 10.0);
    REQUIRE(wait_for_goto_dispatch(mount));
    advance_polling(clock, 80s);
    REQUIRE(wait_until([&] { return mount.count(":Q#") > stops; }, 10s));
}

}  // namespace

// ── PulseGuide ─────────────────────────────────────────────────────────────────────────────────────────────────

TEST_CASE("iOptron telescope - an RA pulse before any RA read predicts the next read from the polled position",
          "[ioptron][telescope][unit][fake][pulseguide][mutation]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(300));  // a hang fails, not stalls
    FakeIoptronMount mount("0025", 0.0);
    REQUIRE(mount.ok());
    mount.set_position(3.0, 10.0);
    FakeTaskClock clock;
    auto driver = connected_driver(mount, clock);

    driver->pulse_guide(2, 1000);
    CHECK(std::abs(driver->get_right_ascension() - 3.0) < 0.01);
    driver->set_connected(false);
}

TEST_CASE("iOptron telescope - a Dec pulse follows the pier side of the poll's and of a Sync's position read",
          "[ioptron][telescope][unit][fake][pulseguide][mutation]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(300));  // a hang fails, not stalls
    FakeIoptronMount mount("0025", 0.0);
    REQUIRE(mount.ok());
    mount.set_position(6.0, 10.0);
    FakeTaskClock clock;
    auto driver = connected_driver(mount, clock);

    mount.set_pier_side(0);
    poll_tick_until_read(clock, mount);
    driver->pulse_guide(0, 100);
    const std::string east = last_pulse(mount);
    advance_polling(clock, 1s);
    mount.set_pier_side(1);
    poll_tick_until_read(clock, mount);
    driver->pulse_guide(0, 100);
    const std::string west = last_pulse(mount);
    CHECK(east != west);

    // The Sync's own position read puts the side in the frame before any poll does.
    advance_polling(clock, 1s);
    mount.set_pier_side(0);
    poll_tick_until_read(clock, mount);
    io::set_state_poll_paused_for_testing(*driver, true);
    mount.set_pier_side(1);
    driver->sync_to_coordinates(6.0, 10.0);
    driver->pulse_guide(0, 100);
    CHECK(last_pulse(mount) == west);
    io::set_state_poll_paused_for_testing(*driver, false);
    driver->set_connected(false);
}

TEST_CASE("iOptron telescope - PulseGuide with no status in the frame yet is not taken for parked",
          "[ioptron][telescope][unit][fake][pulseguide][mutation]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(300));  // a hang fails, not stalls
    FakeIoptronMount mount("0025", 0.0);
    REQUIRE(mount.ok());
    FakeTaskClock clock;
    auto driver = make_driver(mount, clock);
    io::set_state_poll_paused_for_testing(*driver, true);
    mount.set_fail_reads(true);  // the connect's seed gets no status
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    mount.set_fail_reads(false);

    CHECK_NOTHROW(driver->pulse_guide(2, 100));
    CHECK(last_pulse(mount) == ":ZS");
    driver->set_connected(false);
}

TEST_CASE("iOptron telescope - a client pulse after a GOTO that landed unpolled sends no settle trim",
          "[ioptron][telescope][unit][fake][pulseguide][mutation]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(300));  // a hang fails, not stalls
    FakeIoptronMount mount("0036", /*landing_ra_error_arcsec=*/12.0);
    REQUIRE(mount.ok());
    FakeTaskClock clock;
    auto driver = connected_driver(mount, clock);
    io::set_state_poll_paused_for_testing(*driver, true);

    driver->slew_to_coordinates_async(13.0, 20.0);
    REQUIRE(wait_for_goto_dispatch(mount));
    advance_polling(clock, 6s);                       // past the GOTO's window, no poll
    driver->pulse_guide(3, 2704);                     // its own status read sees the GOTO stopped
    mount.set_position(13.0 + 12.0 / 54000.0, 20.0);  // the fake's pulse closed the error; the settle error stands
    const int pulses = pulse_commands(mount);
    io::poll_state_now_for_testing(*driver);
    CHECK(pulse_commands(mount) == pulses);
    io::set_state_poll_paused_for_testing(*driver, false);
    driver->abort_slew();
    driver->set_connected(false);
}

// ── GOTO initiators ────────────────────────────────────────────────────────────────────────────────────────────

TEST_CASE("iOptron telescope - a synchronous GOTO after a Sync sends the target less the RA offset",
          "[ioptron][telescope][unit][fake][goto][mutation]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(300));  // a hang fails, not stalls
    FakeIoptronMount mount("0025", 0.0);
    REQUIRE(mount.ok());
    mount.set_position(6.0, 10.0);
    FakeTaskClock clock;
    auto driver = connected_driver(mount, clock);
    driver->set_max_sync_offset_degrees(5.0);
    driver->sync_to_coordinates(6.1, 10.0);

    const auto error = run_stepping_clock(clock, [&] { driver->slew_to_coordinates(8.0, 10.0); });
    CHECK(message_of(error).empty());
    CHECK(last_sent_ra_hours(mount) == Catch::Approx(7.9).margin(1e-4));
    driver->set_connected(false);
}

TEST_CASE("iOptron telescope - AbortSlew during a synchronous equatorial GOTO turns Tracking back on",
          "[ioptron][telescope][unit][fake][goto][mutation]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(300));  // a hang fails, not stalls
    FakeIoptronMount mount("0025", 0.0);
    REQUIRE(mount.ok());
    mount.set_goto_tracks_off(true);  // the accepted GOTO reads status 2 until it is stopped
    FakeTaskClock clock;
    auto driver = connected_driver(mount, clock);

    auto waiter = std::async(std::launch::async, [&]() -> std::exception_ptr {
        try {
            driver->slew_to_coordinates(5.5, 10.0);
        } catch (...) {
            return std::current_exception();
        }
        return nullptr;
    });
    REQUIRE(wait_for_goto_dispatch(mount));
    const int tracking_on = mount.count(":ST1#");
    driver->abort_slew();
    CHECK(mount.count(":ST1#") == tracking_on + 1);
    for (int i = 0; i < 400 && waiter.wait_for(2ms) != std::future_status::ready; ++i) advance_polling(clock, 250ms);
    REQUIRE(waiter.wait_for(0s) == std::future_status::ready);
    static_cast<void>(waiter.get());  // the abort may end the wait with an error; only the restore matters
    driver->set_connected(false);
}

TEST_CASE("iOptron telescope - SlewToTargetAsync sends the stored target Dec and a GOTO stores its target",
          "[ioptron][telescope][unit][fake][goto][mutation]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(300));  // a hang fails, not stalls
    FakeIoptronMount mount("0025", 0.0);
    REQUIRE(mount.ok());
    FakeTaskClock clock;
    auto driver = connected_driver(mount, clock);

    driver->set_target_right_ascension(5.5);
    driver->set_target_declination(15.0);
    driver->slew_to_target_async();
    REQUIRE(wait_for_goto_dispatch(mount));
    CHECK(last_sent_dec_degrees(mount) == Catch::Approx(15.0).margin(1e-4));
    driver->abort_slew();

    driver->slew_to_coordinates_async(4.0, 12.5);
    REQUIRE(wait_for_goto_dispatch(mount, 1));
    CHECK(driver->get_target_right_ascension() == Catch::Approx(4.0));
    CHECK(driver->get_target_declination() == Catch::Approx(12.5));
    driver->abort_slew();
    driver->set_connected(false);
}

TEST_CASE("iOptron telescope - a GOTO to Dec -90 with no Sync offset goes out",
          "[ioptron][telescope][unit][fake][goto][mutation]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(300));  // a hang fails, not stalls
    FakeIoptronMount mount("0025", 0.0);
    REQUIRE(mount.ok());
    FakeTaskClock clock;
    auto driver = connected_driver(mount, clock);

    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(0.0, -90.0));
    REQUIRE(wait_for_goto_dispatch(mount));
    CHECK(last_sent_dec_degrees(mount) == Catch::Approx(-90.0).margin(1e-4));
    driver->abort_slew();
    driver->set_connected(false);
}

TEST_CASE("iOptron telescope - SlewToAltAzAsync runs the handoff hook before its handoff lock",
          "[ioptron][telescope][unit][fake][goto][altaz][mutation]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(300));  // a hang fails, not stalls
    FakeIoptronMount mount("0025", 0.0);
    REQUIRE(mount.ok());
    mount.set_system_status(0);  // stopped, Tracking off: an Alt/Az slew needs it
    FakeTaskClock clock;
    HeldSlewBody body;
    std::atomic<int> handoffs{0};
    auto driver = held_body_driver(mount, clock, body, [&] { handoffs.fetch_add(1); });
    body.release();

    driver->slew_to_alt_az_async(45.0, 90.0);
    CHECK(handoffs.load() == 1);
    REQUIRE(wait_for_goto_dispatch(mount));
    driver->abort_slew();
    driver->set_connected(false);
}

TEST_CASE("iOptron telescope - both Alt/Az slews store the RA/Dec they send as the target, and SlewToAltAz waits",
          "[ioptron][telescope][unit][fake][goto][altaz][mutation]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(300));  // a hang fails, not stalls
    for (const bool synchronous : {false, true}) {
        CAPTURE(synchronous);
        FakeIoptronMount mount("0025", 0.0);
        REQUIRE(mount.ok());
        mount.set_system_status(0);  // stopped, Tracking off: an Alt/Az slew needs it
        FakeTaskClock clock;
        auto driver = connected_driver(mount, clock);

        if (synchronous) {
            const auto error = run_stepping_clock(clock, [&] { driver->slew_to_alt_az(45.0, 90.0); });
            REQUIRE(message_of(error).empty());
            CHECK_FALSE(driver->get_slewing());  // the call returns once the mount has landed
        } else {
            driver->slew_to_alt_az_async(45.0, 90.0);
            REQUIRE(wait_for_goto_dispatch(mount));
        }
        double ra = -1.0;
        double dec = -999.0;
        REQUIRE_NOTHROW(ra = driver->get_target_right_ascension());
        REQUIRE_NOTHROW(dec = driver->get_target_declination());
        CHECK(ra >= 0.0);
        CHECK(ra < 24.0);
        CHECK(ra == Catch::Approx(last_sent_ra_hours(mount)).margin(1e-4));
        CHECK(dec == Catch::Approx(last_sent_dec_degrees(mount)).margin(1e-4));
        driver->abort_slew();
        driver->set_connected(false);
    }
}

TEST_CASE("iOptron telescope - SlewToAltAz reads a site older than its TTL again",
          "[ioptron][telescope][unit][fake][goto][altaz][mutation]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(300));  // a hang fails, not stalls
    FakeIoptronMount mount("0025", 0.0);
    REQUIRE(mount.ok());
    mount.set_system_status(0);
    FakeTaskClock clock;
    auto driver = connected_driver(mount, clock);
    advance_polling(clock, 61s);  // past the connect grace and the 60 s site TTL

    const int site_reads = mount.count(":GUT#");
    const auto error = run_stepping_clock(clock, [&] { driver->slew_to_alt_az(45.0, 90.0); });
    CHECK(message_of(error).empty());
    CHECK(mount.count(":GUT#") > site_reads);
    driver->set_connected(false);
}

TEST_CASE("iOptron telescope - PulseGuide is refused while an async GOTO's body has yet to send it",
          "[ioptron][telescope][unit][fake][goto][pulseguide][mutation]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(300));  // a hang fails, not stalls
    for (const bool altaz : {false, true}) {
        CAPTURE(altaz);
        FakeIoptronMount mount("0025", 0.0);
        REQUIRE(mount.ok());
        if (altaz) mount.set_system_status(0);  // Tracking off: an Alt/Az slew needs it
        FakeTaskClock clock;
        HeldSlewBody body;
        auto driver = held_body_driver(mount, clock, body);

        if (altaz) {
            driver->slew_to_alt_az_async(45.0, 90.0);
        } else {
            driver->slew_to_coordinates_async(5.5, 10.0);
        }
        require_alpaca_error([&] { driver->pulse_guide(2, 100); }, AlpacaError::InvalidOperation);
        body.release();
        REQUIRE(wait_for_goto_dispatch(mount));
        driver->abort_slew();
        driver->set_connected(false);
    }
}

TEST_CASE("iOptron telescope - Slewing stays true for an async GOTO whose body has yet to send it",
          "[ioptron][telescope][unit][fake][goto][mutation]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(300));  // a hang fails, not stalls
    FakeIoptronMount mount("0025", 0.0);
    REQUIRE(mount.ok());
    mount.set_position(5.5, 10.0);  // already on the target, so a landing check would land it at once
    FakeTaskClock clock;
    HeldSlewBody body;
    auto driver = held_body_driver(mount, clock, body);

    driver->slew_to_coordinates_async(5.5, 10.0);
    poll_tick_until_read(clock, mount);
    CHECK(driver->get_slewing());
    body.release();
    REQUIRE(wait_for_goto_dispatch(mount));
    driver->abort_slew();
    driver->set_connected(false);
}

TEST_CASE("iOptron telescope - the Alt/Az GOTO body refuses a mount that parked or faulted after the initiator",
          "[ioptron][telescope][unit][fake][goto][altaz][mutation]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(300));  // a hang fails, not stalls
    for (const bool faulted : {false, true}) {
        CAPTURE(faulted);
        FakeIoptronMount mount("0025", 0.0);
        REQUIRE(mount.ok());
        mount.set_system_status(0);  // Tracking off: an Alt/Az slew needs it
        FakeTaskClock clock;
        HeldSlewBody body;
        auto driver = held_body_driver(mount, clock, body);

        driver->slew_to_alt_az_async(45.0, 90.0);
        if (faulted) {
            latch_fault(*driver, clock, mount);
            mount.set_fail_reads(false);  // a read in the body would now succeed
        } else {
            mount.set_system_status(6);
            poll_tick_until_read(clock, mount);
        }
        std::atomic<bool> refused{false};
        alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Info, [&](auto, std::string_view text) {
            if (text.starts_with("SlewToAltAzAsync dispatch failed")) refused = true;
        });
        body.release();
        CHECK(wait_until([&] { return refused.load() || mount.count(":MS1#") > 0; }, 10s));
        CHECK(refused.load());
        CHECK(mount.count(":MS1#") == 0);
        driver->set_connected(false);
    }
}

TEST_CASE("iOptron telescope - an unanswered GOTO is not confirmed by a status 4 when the mount was already moving",
          "[ioptron][telescope][unit][fake][goto][mutation]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(300));  // a hang fails, not stalls
    FakeIoptronMount mount("0025", 0.0);
    REQUIRE(mount.ok());
    FakeTaskClock clock;
    auto driver = connected_driver(mount, clock);
    mount.set_system_status(2);  // an earlier motion still running
    mount.set_goto_reply("", /*moves=*/false);
    mount.set_status_on_command(":MS1#", 4);
    const int stops = mount.count(":Q#");

    driver->slew_to_coordinates_async(5.5, 10.0);  // the unanswered :MS1# waits out the 5 s reply timeout
    CHECK(wait_until([&] { return mount.count(":Q#") > stops; }, 20s));
    mount.set_system_status(1);
    driver->abort_slew();
    driver->set_connected(false);
}

TEST_CASE("iOptron telescope - a synchronous GOTO at latitude 0 takes the route over the north pole into its deadline",
          "[ioptron][telescope][unit][fake][goto][mutation]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(300));  // a hang fails, not stalls
    FakeIoptronMount mount("0012", 0.0);
    REQUIRE(mount.ok());
    mount.set_goto_tracks_off(true);  // the GOTO never ends
    mount.set_gps(0, 0.0, 0.0);
    mount.set_position(0.0, -80.0);
    FakeTaskClock clock;
    auto driver = connected_driver(mount, clock);

    // 90 degrees of RA, or 340 degrees over the north pole: 2 x 340 / 6 + 10 = 123 s.
    const auto began = clock.now();
    const auto error = run_stepping_clock(clock, [&] { driver->slew_to_coordinates(6.0, -80.0); });
    const auto waited = clock.now() - began;
    CHECK(contains(message_of(error), "SlewToCoordinates timed out"));
    CHECK(waited >= 115s);
    CHECK(waited < 135s);
    driver->set_connected(false);
}

TEST_CASE("iOptron telescope - a failed Unpark send keeps the GOTO window it found",
          "[ioptron][telescope][unit][fake][goto][send-fault][mutation]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(300));  // a hang fails, not stalls
    FakeIoptronMount mount("0025", 0.0);
    REQUIRE(mount.ok());
    FakeTaskClock clock;
    auto driver = connected_driver(mount, clock);

    driver->slew_to_coordinates_async(5.5, 10.0);  // the fake lands at once, on the target
    REQUIRE(wait_for_goto_dispatch(mount));
    {
        IoptronSendFault fault(EHOSTUNREACH, starts_with(":MP0"));
        fault.arm();
        require_alpaca_error([&] { driver->unpark(); }, AlpacaError::DriverException);
        fault.disarm();
        REQUIRE(fault.failed() == 1);
    }
    poll_tick_until_read(clock, mount);  // inside the GOTO's 5 s window
    CHECK(driver->get_slewing());
    driver->abort_slew();
    driver->set_connected(false);
}

// ── Sync ───────────────────────────────────────────────────────────────────────────────────────────────────────

TEST_CASE("iOptron telescope - a Sync stores the synced coordinates as the target",
          "[ioptron][telescope][unit][fake][sync][mutation]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(300));  // a hang fails, not stalls
    FakeIoptronMount mount("0025", 0.0);
    REQUIRE(mount.ok());
    mount.set_position(6.0, 10.0);
    FakeTaskClock clock;
    auto driver = connected_driver(mount, clock);
    driver->set_max_sync_offset_degrees(5.0);

    driver->sync_to_coordinates(6.05, 10.5);
    CHECK(driver->get_target_right_ascension() == Catch::Approx(6.05));
    CHECK(driver->get_target_declination() == Catch::Approx(10.5));
    driver->set_connected(false);
}

TEST_CASE("iOptron telescope - SyncToTarget moves the reported Dec to the target Dec",
          "[ioptron][telescope][unit][fake][sync][mutation]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(300));  // a hang fails, not stalls
    FakeIoptronMount mount("0025", 0.0);
    REQUIRE(mount.ok());
    mount.set_position(6.0, 10.0);
    FakeTaskClock clock;
    auto driver = connected_driver(mount, clock);
    driver->set_max_sync_offset_degrees(5.0);

    driver->set_target_right_ascension(6.0);
    driver->set_target_declination(10.5);
    driver->sync_to_target();
    CHECK(driver->get_declination() == Catch::Approx(10.5).margin(1e-4));
    driver->set_connected(false);
}

TEST_CASE("iOptron telescope - the Sync bound measures from the pointing a first Sync left",
          "[ioptron][telescope][unit][fake][sync][mutation]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(300));  // a hang fails, not stalls
    FakeIoptronMount mount("0025", 0.0);
    REQUIRE(mount.ok());
    mount.set_position(6.0, 10.0);
    FakeTaskClock clock;
    auto driver = connected_driver(mount, clock);
    driver->set_max_sync_offset_degrees(2.0);

    CHECK_NOTHROW(driver->sync_to_coordinates(6.1, 10.0));  // 1.5 degrees of RA
    CHECK_NOTHROW(driver->sync_to_coordinates(6.1, 10.0));  // the pointing is already there
    CHECK_NOTHROW(driver->sync_to_coordinates(6.1, 11.5));  // 1.5 degrees of Dec
    CHECK_NOTHROW(driver->sync_to_coordinates(6.1, 11.5));
    driver->set_connected(false);
}

TEST_CASE("iOptron telescope - a Sync puts the position it read in the frame the getters serve",
          "[ioptron][telescope][unit][fake][sync][mutation]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(300));  // a hang fails, not stalls
    FakeIoptronMount mount("0025", 0.0);
    REQUIRE(mount.ok());
    mount.set_position(6.0, 10.0);
    FakeTaskClock clock;
    auto driver = connected_driver(mount, clock);
    io::set_state_poll_paused_for_testing(*driver, true);

    mount.set_position(7.0, 12.0);  // the mount moved; no poll has seen it
    driver->sync_to_coordinates(7.0, 12.0);
    CHECK(driver->get_right_ascension() == Catch::Approx(7.0).margin(1e-4));
    CHECK(driver->get_declination() == Catch::Approx(12.0).margin(1e-4));
    io::set_state_poll_paused_for_testing(*driver, false);
    driver->set_connected(false);
}

// ── Link loss ──────────────────────────────────────────────────────────────────────────────────────────────────

TEST_CASE("iOptron telescope - a link lost to poll silence names the silence in NotConnected",
          "[ioptron][telescope][unit][fake][link-lost][mutation]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(300));  // a hang fails, not stalls
    FakeIoptronMount mount("0025", 0.0);
    REQUIRE(mount.ok());
    FakeTaskClock clock;
    auto driver = connected_driver(mount, clock);
    age_past_connect_grace(clock);

    io::set_state_poll_paused_for_testing(*driver, true);
    advance_polling(clock, alpacacore::util::kLinkStalenessBound);
    require_alpaca_error([&] { static_cast<void>(driver->get_tracking()); }, AlpacaError::NotConnected);
    io::set_state_poll_paused_for_testing(*driver, false);
    advance_polling(clock, 1s);  // the poll releases the port with its reason
    REQUIRE(wait_until([&] { return !driver->get_link_fault().empty(); }, 5s));
    const std::string message = alpacacore::test::alpaca_error_message(
        [&] { static_cast<void>(driver->get_right_ascension()); }, AlpacaError::NotConnected);
    CHECK(contains(message, "No mount state frame for 30 s"));
    driver->set_connected(false);
}

TEST_CASE("iOptron telescope - a link lost to a standing fault names the fault before the port is released",
          "[ioptron][telescope][unit][fake][link-lost][mutation]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(300));  // a hang fails, not stalls
    FakeIoptronMount mount("0025", 0.0);
    REQUIRE(mount.ok());
    FakeTaskClock clock;
    auto driver = connected_driver(mount, clock);
    age_past_connect_grace(clock);

    latch_fault(*driver, clock, mount);
    const std::string fault = driver->get_link_fault();
    // The poll logs the loss after it set its loss latch and before its handler releases the port: held there, a
    // getter meets a lost link whose wrapper has no reason yet.
    alpacacore::test::Latch held;
    std::string message;
    {
        alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Info, [&](auto, std::string_view text) {
            if (text.starts_with("Link lost")) held.block();
        });
        std::thread stepper([&] { advance_polling(clock, alpacacore::util::kLinkStalenessBound, 500ms); });
        const bool entered = held.wait_entered();
        message = alpacacore::test::alpaca_error_message([&] { static_cast<void>(driver->get_tracking()); },
                                                         AlpacaError::NotConnected);
        held.release();
        stepper.join();
        REQUIRE(entered);
    }
    CHECK(contains(message, fault));
    CHECK_FALSE(contains(message, "stood for"));
    CHECK_FALSE(contains(message, "Mount link lost; Connect again"));
    driver->set_connected(false);
}

// ── Park and Unpark ────────────────────────────────────────────────────────────────────────────────────────────

TEST_CASE("iOptron telescope - Park writes the mount as leaving home into the frame",
          "[ioptron][telescope][unit][fake][park][mutation]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(300));  // a hang fails, not stalls
    FakeIoptronMount mount("0025", 0.0);
    REQUIRE(mount.ok());
    mount.set_system_status(7);  // at home
    FakeTaskClock clock;
    auto driver = connected_driver(mount, clock);
    REQUIRE(driver->get_at_home());
    io::set_state_poll_paused_for_testing(*driver, true);

    driver->park();
    CHECK_FALSE(driver->get_at_home());
    io::set_state_poll_paused_for_testing(*driver, false);
    driver->abort_slew();
    driver->set_connected(false);
}

TEST_CASE("iOptron telescope - a HEM27 Park reads no park position",
          "[ioptron][telescope][unit][fake][park][mutation]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(300));  // a hang fails, not stalls
    FakeIoptronMount mount("0025", 0.0);
    REQUIRE(mount.ok());
    FakeTaskClock clock;
    auto driver = connected_driver(mount, clock);

    driver->park();
    CHECK(mount.count(":MP1#") == 1);
    CHECK(mount.count(":GPC#") == 0);
    driver->abort_slew();
    driver->set_connected(false);
}

TEST_CASE("iOptron telescope - Unpark disarms the HAE29C wedged-park finalizer",
          "[ioptron][telescope][unit][fake][park][mutation]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(300));  // a hang fails, not stalls
    FakeIoptronMount mount("0036", 0.0);
    REQUIRE(mount.ok());
    mount.set_alt_az(30.0, 180.0);
    mount.set_park_position_reply("10800000064800000#");  // Alt 30, Az 180: where the mount points
    FakeTaskClock clock;
    auto driver = connected_driver(mount, clock);

    driver->park();
    REQUIRE(mount.count(":GPC#") >= 1);
    mount.set_system_status(6);  // parked: the finalizer has nothing left to do
    poll_tick_until_read(clock, mount);
    const int tracking_off = mount.count(":ST0#");
    driver->unpark();
    mount.set_system_status(2);  // the unpark moves off the park position
    poll_tick_until_read(clock, mount);
    poll_tick_until_read(clock, mount);
    CHECK(mount.count(":ST0#") == tracking_off);
    mount.set_system_status(1);
    driver->set_connected(false);
}

TEST_CASE("iOptron telescope - PulseGuide is refused while a Park's window covers a stopped-looking status",
          "[ioptron][telescope][unit][fake][park][pulseguide][mutation]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(300));  // a hang fails, not stalls
    FakeIoptronMount mount("0025", 0.0);
    REQUIRE(mount.ok());
    FakeTaskClock clock;
    auto driver = connected_driver(mount, clock);

    driver->park();
    poll_tick_until_read(clock, mount);  // the firmware's old status 1, inside the 5 s window
    require_alpaca_error([&] { driver->pulse_guide(2, 100); }, AlpacaError::InvalidOperation);
    driver->abort_slew();
    driver->set_connected(false);
}

TEST_CASE("iOptron telescope - Unpark ends the stop check AbortSlew started",
          "[ioptron][telescope][unit][fake][park][stop-verify][mutation]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(300));  // a hang fails, not stalls
    FakeIoptronMount mount("0025", 0.0);
    REQUIRE(mount.ok());
    FakeTaskClock clock;
    auto driver = connected_driver(mount, clock);

    driver->abort_slew();
    mount.set_system_status(2);  // the unpark below moves the mount
    driver->unpark();
    const int stops = mount.count(":Q#");
    const int ra_stops = mount.count(":qR#");
    static_cast<void>(advance_verify_until(clock, [] { return false; }, 3s));
    CHECK(mount.count(":Q#") == stops);
    CHECK(mount.count(":qR#") == ra_stops);
    mount.set_system_status(1);
    driver->set_connected(false);
}

TEST_CASE("iOptron telescope - AbortSlew with a stale frame that is not parked sends no status read",
          "[ioptron][telescope][unit][fake][abort][mutation]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(300));  // a hang fails, not stalls
    FakeIoptronMount mount("0025", 0.0);
    REQUIRE(mount.ok());
    FakeTaskClock clock;
    auto driver = connected_driver(mount, clock);
    io::set_state_poll_paused_for_testing(*driver, true);
    advance_polling(clock, 2s);  // the frame is now stale

    mount.set_system_status(6);  // a read now would say parked
    CHECK_NOTHROW(driver->abort_slew());
    io::set_state_poll_paused_for_testing(*driver, false);
    mount.set_system_status(1);
    driver->set_connected(false);
}

// ── Synchronous GOTO landing ───────────────────────────────────────────────────────────────────────────────────

TEST_CASE("iOptron telescope - a synchronous GOTO lands at once on the target and after three steady reads off it",
          "[ioptron][telescope][unit][fake][goto][landing][mutation]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(300));  // a hang fails, not stalls
    {
        LandingRig rig(0.0);
        const auto run = run_landing(rig, 5.5, 20.0);
        CHECK(message_of(run.error).empty());
        CHECK(run.reads == 1);
    }
    {
        LandingRig rig(300.0);  // 300 arcsec of RA off: not on the target, not a far miss
        const auto run = run_landing(rig, 5.5, 20.0);
        CHECK(message_of(run.error).empty());
        CHECK(run.reads == 4);
    }
}

TEST_CASE("iOptron telescope - failed landing reads restart the steady count and fail the GOTO only three in a row",
          "[ioptron][telescope][unit][fake][goto][landing][mutation]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(300));  // a hang fails, not stalls
    for (const double target_ra : {0.0, 18.0}) {
        CAPTURE(target_ra);
        LandingRig rig(0.0);
        const auto run = run_landing(rig, target_ra, 20.0, [&](int read) {
            if (read == 0) rig.mount.set_position(target_ra, 20.05);  // 180 arcsec of Dec off
            if (read == 1 || read == 2) rig.mount.fail_next_position_reads(1);
        });
        CHECK(message_of(run.error).empty());
        CHECK(run.reads == 7);
    }
}

TEST_CASE("iOptron telescope - a landing read is steady only when both axes moved under 30 arcsec",
          "[ioptron][telescope][unit][fake][goto][landing][mutation]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(300));  // a hang fails, not stalls
    SECTION("the Dec moves twice") {
        LandingRig rig(0.0);
        const auto run = run_landing(rig, 5.5, 20.0, [&](int read) {
            const double steps = read == 0 ? 0.0 : read < 3 ? 1.0 : 2.0;  // 100 arcsec each
            rig.mount.set_position(5.5, 20.05 + steps * 100.0 / 3600.0);
        });
        CHECK(message_of(run.error).empty());
        CHECK(run.reads == 7);
    }
    SECTION("the Dec moves exactly 30 arcsec a read, then stops") {
        LandingRig rig(0.0);
        const auto run = run_landing(rig, 5.5, 0.05, [&](int read) {
            rig.mount.set_position(5.5, (read < 6 && read % 2 == 1) ? 30.0 / 3600.0 : 0.0);
        });
        CHECK(message_of(run.error).empty());
        CHECK(run.reads == 10);
    }
    SECTION("the RA moves exactly 30 arcsec a read, then stops") {
        LandingRig rig(0.0);
        const auto run = run_landing(rig, 180.0 / 54000.0, 0.0, [&](int read) {
            rig.mount.set_position((read < 6 && read % 2 == 1) ? 3000.0 / 5400000.0 : 0.0, 0.0);
        });
        CHECK(message_of(run.error).empty());
        CHECK(run.reads == 10);
    }
}

TEST_CASE("iOptron telescope - a synchronous GOTO's far miss is measured on the sky, on each axis, and named",
          "[ioptron][telescope][unit][fake][goto][landing][mutation]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(300));  // a hang fails, not stalls
    SECTION("1000 arcsec of RA at Dec 60 is 500 on the sky: a landing") {
        LandingRig rig(1000.0);
        CHECK(message_of(run_landing(rig, 5.5, 60.0).error).empty());
    }
    SECTION("exactly 600 arcsec of RA at Dec 0 is a landing") {
        LandingRig rig(600.0);
        CHECK(message_of(run_landing(rig, 0.0, 0.0).error).empty());
    }
    SECTION("exactly 600 arcsec of Dec is a landing") {
        LandingRig rig(0.0);
        const auto run = run_landing(rig, 5.5, 0.0, [&](int read) {
            if (read == 0) rig.mount.set_position(5.5, 600.0 / 3600.0);
        });
        CHECK(message_of(run.error).empty());
    }
    SECTION("3600 arcsec of RA at Dec 0 fails and names it") {
        LandingRig rig(3600.0);
        const auto run = run_landing(rig, 5.5, 0.0);
        CHECK(contains(message_of(run.error), "the mount stopped 3600 arcsec (RA) and 0 arcsec (Dec) from the target"));
    }
    SECTION("1800 arcsec of Dec fails and names it") {
        LandingRig rig(0.0);
        const auto run = run_landing(rig, 5.5, 20.0, [&](int read) {
            if (read == 0) rig.mount.set_position(5.5, 20.5);
        });
        CHECK(contains(message_of(run.error), "the mount stopped 0 arcsec (RA) and 1800 arcsec (Dec) from the target"));
    }
}

// ── Zero search ────────────────────────────────────────────────────────────────────────────────────────────────

TEST_CASE("iOptron telescope - a zero search whose motion only a command's status read saw lands at the zero",
          "[ioptron][telescope][unit][fake][zero-search][mutation]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(300));  // a hang fails, not stalls
    FakeIoptronMount mount("0036", 0.0);
    REQUIRE(mount.ok());
    mount.set_system_status(7);  // the false zero
    FakeTaskClock clock;
    auto driver = connected_driver(mount, clock);
    age_past_connect_grace(clock);
    io::set_state_poll_paused_for_testing(*driver, true);

    driver->find_home();
    REQUIRE(mount.count(":MSH#") == 1);
    mount.set_system_status(2);
    advance_polling(clock, 6s);  // past the search's 5 s window, no poll
    require_alpaca_error([&] { driver->pulse_guide(2, 100); }, AlpacaError::InvalidOperation);  // reads the 2
    mount.set_system_status(7);
    io::poll_state_now_for_testing(*driver);
    CHECK_FALSE(driver->get_slewing());
    CHECK(driver->get_at_home());
    CHECK(mount.count(":MSH#") == 1);
    io::set_state_poll_paused_for_testing(*driver, false);
    driver->set_connected(false);
}

TEST_CASE("iOptron telescope - a zero search stopped at its bound names the 120 s bound and leaves no driver motion",
          "[ioptron][telescope][unit][fake][zero-search][mutation]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(300));  // a hang fails, not stalls
    FakeIoptronMount mount("0036", 0.0);
    REQUIRE(mount.ok());
    mount.set_system_status(7);
    FakeTaskClock clock;
    auto driver = connected_driver(mount, clock);
    age_past_connect_grace(clock);

    driver->find_home();
    mount.set_system_status(2);
    advance_polling(clock, 121s);
    REQUIRE(wait_until([&] { return mount.count(":Q#") == 1; }, 5s));
    CHECK(contains(slewing_failure(*driver), "did not reach the zero position within 120 s"));
    CHECK_NOTHROW(driver->pulse_guide(2, 100));  // the search ended: no driver motion is left to refuse it for
    driver->abort_slew();
    driver->set_connected(false);
}

TEST_CASE("iOptron telescope - Disconnect ends and joins the zero search watchdog",
          "[ioptron][telescope][unit][fake][zero-search][mutation]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(300));  // a hang fails, not stalls
    FakeIoptronMount mount("0036", 0.0);
    REQUIRE(mount.ok());
    mount.set_system_status(7);
    FakeTaskClock clock;
    auto driver = connected_driver(mount, clock);
    auto exited = std::make_shared<std::atomic<bool>>(true);
    io::set_zero_search_watchdog_spawn_for_testing(*driver, noting_spawn(exited));

    driver->find_home();
    REQUIRE(wait_until([&] { return !exited->load(); }, 5s));
    mount.set_system_status(2);
    driver->set_connected(false);
    CHECK(exited->load());
    for (int i = 0; i < 100 && !exited->load(); ++i) {  // release a body a mutant left waiting
        clock.advance(200s);
        std::this_thread::sleep_for(10ms);
    }
}

// ── The motion bound stop ──────────────────────────────────────────────────────────────────────────────────────

TEST_CASE("iOptron telescope - a GOTO stopped at its deadline is INFO and leaves both axes free to guide",
          "[ioptron][telescope][unit][fake][motion-bound][mutation]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(300));  // a hang fails, not stalls
    FakeIoptronMount mount("0025", 0.0);
    REQUIRE(mount.ok());
    mount.set_goto_tracks_off(true);  // the GOTO reads status 2 until a :Q#
    FakeTaskClock clock;
    auto driver = connected_driver(mount, clock);
    std::mutex mutex;
    std::vector<alpacacore::logging::LogLevel> levels;
    alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Info, [&](auto level, std::string_view message) {
        if (message.find("did not end within") == std::string_view::npos) return;
        std::lock_guard<std::mutex> lock(mutex);
        levels.push_back(level);
    });

    run_goto_past_its_deadline(*driver, clock, mount);
    static_cast<void>(advance_verify_until(clock, [] { return false; }, 3s));  // the stop check verifies the stop
    {
        std::lock_guard<std::mutex> lock(mutex);
        REQUIRE_FALSE(levels.empty());
        CHECK(levels.front() == alpacacore::logging::LogLevel::Info);
    }
    CHECK_NOTHROW(driver->pulse_guide(2, 100));
    CHECK_NOTHROW(driver->pulse_guide(0, 100));
    driver->abort_slew();
    driver->set_connected(false);
}

TEST_CASE("iOptron telescope - a deadline stop the mount could not be sent is WARN",
          "[ioptron][telescope][unit][fake][motion-bound][send-fault][mutation]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(300));  // a hang fails, not stalls
    FakeIoptronMount mount("0025", 0.0);
    REQUIRE(mount.ok());
    mount.set_goto_tracks_off(true);
    FakeTaskClock clock;
    auto driver = connected_driver(mount, clock);
    std::mutex mutex;
    std::vector<alpacacore::logging::LogLevel> levels;
    alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Info, [&](auto level, std::string_view message) {
        if (message.find("did not end within") == std::string_view::npos) return;
        std::lock_guard<std::mutex> lock(mutex);
        levels.push_back(level);
    });

    IoptronSendFault fault(EHOSTUNREACH, [](const std::string& command) { return command == ":Q#"; });
    driver->slew_to_coordinates_async(5.5, 10.0);
    REQUIRE(wait_for_goto_dispatch(mount));
    fault.arm();
    advance_polling(clock, 80s);
    REQUIRE(wait_until([&] { return fault.failed() >= 1; }, 10s));
    fault.disarm();
    REQUIRE(wait_until(
        [&] {
            std::lock_guard<std::mutex> lock(mutex);
            return !levels.empty();
        },
        5s));
    {
        std::lock_guard<std::mutex> lock(mutex);
        CHECK(levels.front() == alpacacore::logging::LogLevel::Warn);
    }
    CHECK(contains(slewing_failure(*driver), "stopping the mount failed"));
    driver->abort_slew();
    driver->set_connected(false);
}

TEST_CASE("iOptron telescope - a GOTO deadline stop forgets the Tracking a jog under it started from",
          "[ioptron][telescope][unit][fake][motion-bound][moveaxis][mutation]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(300));  // a hang fails, not stalls
    FakeIoptronMount mount("0025", 0.0);
    REQUIRE(mount.ok());
    mount.set_goto_tracks_off(true);
    FakeTaskClock clock;
    auto driver = connected_driver(mount, clock);
    driver->set_move_axis_time_limit(150s);

    driver->move_axis(0, kJogRate);                     // Tracking on before the jog
    run_goto_past_its_deadline(*driver, clock, mount);  // a GOTO under the jog, stopped at its deadline
    static_cast<void>(advance_verify_until(clock, [] { return false; }, 3s));  // verified: Tracking back on

    mount.set_system_status(0);  // Tracking off now
    advance_polling(clock, 3s);  // past the read-back window of the restored Tracking
    const int tracking_on = mount.count(":ST1#");
    driver->move_axis(0, kJogRate);
    driver->move_axis(0, 0.0);  // the jog's end restores the Tracking from before it: off
    CHECK(mount.count(":ST1#") == tracking_on);
    driver->set_connected(false);
}

// ── The stop check ─────────────────────────────────────────────────────────────────────────────────────────────

TEST_CASE("iOptron telescope - a stop check that cannot start is named in the stored failure",
          "[ioptron][telescope][unit][fake][stop-verify][mutation]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(300));  // a hang fails, not stalls
    for (const bool deadline : {false, true}) {
        CAPTURE(deadline);
        FakeIoptronMount mount("0025", 0.0);
        REQUIRE(mount.ok());
        mount.set_goto_tracks_off(true);
        FakeTaskClock clock;
        auto driver = connected_driver(mount, clock);
        io::set_stop_verify_spawn_for_testing(*driver, [](std::function<void()>) -> std::thread {
            throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
        });

        if (deadline) {
            run_goto_past_its_deadline(*driver, clock, mount);
            REQUIRE(wait_until([&] { return contains(slewing_failure(*driver), "could not be verified"); }, 5s));
            CHECK(contains(slewing_failure(*driver), "the mount was stopped; The stop could not be verified: "));
        } else {
            driver->abort_slew();
            CHECK(slewing_failure(*driver).rfind("The stop could not be verified: ", 0) == 0);
        }
        driver->abort_slew();
        driver->set_connected(false);
    }
}

TEST_CASE("iOptron telescope - a stop check ends at its next step once a newer GOTO owns the mount",
          "[ioptron][telescope][unit][fake][stop-verify][mutation]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(300));  // a hang fails, not stalls
    FakeIoptronMount mount("0025", 0.0);
    REQUIRE(mount.ok());
    FakeTaskClock clock;
    auto driver = connected_driver(mount, clock);
    auto exited = std::make_shared<std::atomic<bool>>(true);
    io::set_stop_verify_spawn_for_testing(*driver, noting_spawn(exited));

    mount.set_system_status(2);  // the stop never verifies
    driver->abort_slew();
    REQUIRE(wait_until([&] { return !exited->load(); }, 5s));
    driver->slew_to_coordinates_async(5.5, 10.0);  // a newer claim on both axes
    REQUIRE(wait_for_goto_dispatch(mount));
    for (int i = 0; i < 2; ++i) {
        clock.advance(250ms);
        static_cast<void>(clock.wait_for_woken_settled(5s));
    }
    CHECK(wait_until([&] { return exited->load(); }, 1s));
    mount.set_system_status(1);
    driver->abort_slew();
    static_cast<void>(advance_verify_until(clock, [&] { return exited->load(); }, 8s));
    driver->set_connected(false);
}

TEST_CASE("iOptron telescope - a verified stop leaves no relink stop for a Connect over a lost link",
          "[ioptron][telescope][unit][fake][stop-verify][link-lost][mutation]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(300));  // a hang fails, not stalls
    FakeIoptronMount mount("0025", 0.0);
    REQUIRE(mount.ok());
    mount.set_goto_tracks_off(true);  // a GOTO reads status 2 until a :Q#, which stops it
    FakeTaskClock clock;
    auto driver = connected_driver(mount, clock);
    auto exited = std::make_shared<std::atomic<bool>>(true);
    io::set_stop_verify_spawn_for_testing(*driver, noting_spawn(exited));

    SECTION("an AbortSlew's stop") {
        driver->abort_slew();  // the mount is still: the check verifies the stop
    }
    SECTION("a GOTO deadline's stop") { run_goto_past_its_deadline(*driver, clock, mount); }
    REQUIRE(wait_until([&] { return !exited->load(); }, 5s));
    REQUIRE(advance_verify_until(clock, [&] { return exited->load(); }, 5s));
    latch_fault(*driver, clock, mount);
    advance_polling(clock, alpacacore::util::kLinkStalenessBound);  // the poll loses the link
    require_alpaca_error([&] { static_cast<void>(driver->get_tracking()); }, AlpacaError::NotConnected);
    REQUIRE_FALSE(driver->get_connected());

    mount.set_fail_reads(false);
    const auto sent = mount.commands().size();
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    const auto log = mount.commands();
    REQUIRE(log.size() > sent);
    CHECK(log[sent] != ":Q#");
    driver->set_connected(false);
}

TEST_CASE("iOptron telescope - a GOTO deadline stop starts its stop check at once, not at the next poll",
          "[ioptron][telescope][unit][fake][motion-bound][stop-verify][mutation]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(300));  // a hang fails, not stalls
    FakeIoptronMount mount("0025", 0.0);
    REQUIRE(mount.ok());
    mount.set_goto_tracks_off(true);
    FakeTaskClock clock;
    auto driver = connected_driver(mount, clock);
    const auto bound = note_motion_bound(*driver);
    const auto check = note_stop_check(*driver);

    driver->slew_to_coordinates_async(5.5, 10.0);  // a 73 s deadline
    REQUIRE(wait_for_goto_dispatch(mount));
    REQUIRE(bound_waits(clock, *bound));
    advance_polling(clock, 72s);
    io::set_state_poll_paused_for_testing(*driver, true);
    const int tracking_on = mount.count(":ST1#");
    advance_polling(clock, 2s);  // the deadline: the watchdog stops the mount
    REQUIRE(mount.count(":Q#") == 1);
    // The verified stop turns Tracking back on (#2762); no poll runs meanwhile.
    CHECK(advance_check_until(clock, *check, [&] { return mount.count(":ST1#") > tracking_on; }, 4s));
    io::set_state_poll_paused_for_testing(*driver, false);
    driver->abort_slew();
    driver->set_connected(false);
}

TEST_CASE("iOptron telescope - a deadline stop the mount ignores ends the GOTO as driver motion for PulseGuide",
          "[ioptron][telescope][unit][fake][motion-bound][pulseguide][mutation]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(300));  // a hang fails, not stalls
    FakeIoptronMount mount("0025", 0.0);
    REQUIRE(mount.ok());
    mount.ignore_stops(1000);  // the GOTO runs (status 2) whatever :Q# says
    FakeTaskClock clock;
    auto driver = connected_driver(mount, clock);
    const auto bound = note_motion_bound(*driver);

    driver->slew_to_coordinates_async(5.5, 10.0);  // a 73 s deadline
    REQUIRE(wait_for_goto_dispatch(mount));
    REQUIRE(bound_waits(clock, *bound));
    advance_polling(clock, 72s);
    REQUIRE(advance_verify_until(clock, [&] { return mount.count(":Q#") >= 1; }, 10s));  // the deadline's stop
    CHECK_NOTHROW(driver->pulse_guide(2, 100));
    CHECK_NOTHROW(driver->pulse_guide(0, 100));
    driver->set_connected(false);
}

TEST_CASE("iOptron telescope - a GOTO is not trimmed while a jog cap's stored outcome stands",
          "[ioptron][telescope][unit][fake][moveaxis][mutation]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(300));  // a hang fails, not stalls
    FakeIoptronMount mount("0036", /*landing_ra_error_arcsec=*/12.0);
    REQUIRE(mount.ok());
    FakeTaskClock clock;
    auto driver = connected_driver(mount, clock);
    driver->set_move_axis_time_limit(5s);
    io::set_state_poll_paused_for_testing(*driver, true);

    driver->move_axis(0, kJogRate);
    driver->slew_to_coordinates_async(5.5, 10.0);  // lands at once, 12 arcsec east, under the jog
    REQUIRE(wait_for_goto_dispatch(mount));
    REQUIRE(advance_verify_until(clock, [&] { return !slewing_failure(*driver).empty(); }, 10s));  // the cap's stop
    const int pulses = pulse_commands(mount);
    io::poll_state_now_for_testing(*driver);
    CHECK(pulse_commands(mount) == pulses);
    io::set_state_poll_paused_for_testing(*driver, false);
    driver->abort_slew();
    driver->set_connected(false);
}

TEST_CASE("iOptron telescope - a HAE29C GOTO settle error is trimmed up to three times",
          "[ioptron][telescope][unit][fake][goto][trim][mutation]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(300));  // a hang fails, not stalls
    FakeIoptronMount mount("0036", /*landing_ra_error_arcsec=*/20.0);
    REQUIRE(mount.ok());
    FakeTaskClock clock;
    auto driver = connected_driver(mount, clock);
    const double off_ra = 5.5 + 20.0 / 54000.0;  // 20 arcsec east of the target

    driver->slew_to_coordinates_async(5.5, 10.0);
    REQUIRE(wait_for_goto_dispatch(mount));
    int pulses = pulse_commands(mount);
    for (int tick = 0; tick < 100; ++tick) {
        advance_polling(clock, 250ms);
        if (pulse_commands(mount) > pulses) {  // a trim closed the error: the mount settles off again
            pulses = pulse_commands(mount);
            mount.set_position(off_ra, 10.0);
        }
    }
    CHECK(pulses == 3);
    driver->abort_slew();
    driver->set_connected(false);
}
