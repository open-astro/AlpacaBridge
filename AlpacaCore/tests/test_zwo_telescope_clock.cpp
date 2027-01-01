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

// ZWO telescope waits on the TaskClock (decision 0005): every timed wait and deadline in
// zwo_telescope_driver.cpp reads the injected clock. Each case drives one wait through
// FakeZwoMount and FakeTaskClock::advance() and never sleeps on the clock under test; a wait
// that fell back to the host clock would not move when the test advances, and the case fails.

#include <alpacacore/telescope_driver.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/link_health.h>
#include <alpacacore/util/motion_policy.h>
#include <alpacacore/util/serial_io.h>
#include <alpacacore/vendor/zwo/zwo_mount_protocol_wrapper.h>
#include <alpacacore/vendor/zwo/zwo_telescope_driver.h>
#include <sys/socket.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <functional>
#include <future>
#include <initializer_list>
#include <list>
#include <memory>
#include <mutex>
#include <stdexcept>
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
using alpacacore::AlpacaException;
using alpacacore::TelescopeDriver;
using alpacacore::test::FakeTaskClock;
using alpacacore::test::FakeZwoMount;
using alpacacore::test::require_alpaca_error;
using namespace std::chrono_literals;

constexpr auto kReal = 5s;  // real-time bound on a rendezvous, never a driver timer
// The response timeout of a case whose ":Gps#" goes silent: each silent query costs it on the wire, in real time
// (#3274). It stays under the wrapper's 600 ms owed-reply bound, so the ":GU#" after a silent ":Gps#" spends its whole
// timeout inside the owed window. The rig's default of 1000 ms, for a busy host, is past that bound.
constexpr int kSilentTimeoutMs = 200;

// The driver's view of a FakeTaskClock, plus a one-shot hook inside one thread's now(): the driver reads the time under
// its state lock and between its checks, so the hook runs another client's call exactly there.
class ReadHookClock final : public alpacacore::util::TaskClock {
public:
    explicit ReadHookClock(FakeTaskClock& inner) : inner_(inner) {}
    // @p hook runs on @p thread inside its @p nth now() from here, before the time is read.
    void arm(std::thread::id thread, int nth, std::function<void()> hook) {
        std::lock_guard<std::mutex> lock(mutex_);
        thread_ = thread;
        left_ = nth;
        hook_ = std::move(hook);
    }
    clock::time_point now() const override {
        std::function<void()> hook;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (hook_ && thread_ == std::this_thread::get_id() && --left_ == 0) hook = std::exchange(hook_, nullptr);
        }
        if (hook) hook();
        return inner_.now();
    }
    bool wait_for(std::unique_lock<std::mutex>& lock, std::condition_variable& cv, std::chrono::nanoseconds timeout,
                  const std::function<bool()>& pred) override {
        return inner_.wait_for(lock, cv, timeout, pred);
    }
    void sleep_for(std::chrono::nanoseconds duration) override { inner_.sleep_for(duration); }
    void task_started(std::thread::id thread) override { inner_.task_started(thread); }
    void task_returned() override { inner_.task_returned(); }

private:
    FakeTaskClock& inner_;
    mutable std::mutex mutex_;
    mutable std::function<void()> hook_;
    std::thread::id thread_;
    mutable int left_ = 0;
};

struct Rig {
    FakeTaskClock clock;
    ReadHookClock driver_clock{clock};
    FakeZwoMount mount;
    alpacacore::test::Latch disconnecting;  // holds start_disconnect()'s Disconnect
    std::atomic<bool> body_returned{false};
    alpacacore::test::CountedBodies gotos;  // GOTO setup bodies
    std::unique_ptr<TelescopeDriver> driver;
    std::mutex losing;                   // held while lose_link() runs
    std::list<std::future<void>> calls;  // callers started with call(); finished before the driver is destroyed

    explicit Rig(std::string model = "AM5N", bool configured_site = true, int response_timeout_ms = 1000)
        : mount(clock, std::move(model)) {
        alpacacore::vendor::zwo::ConnectionInfo info;
        info.type = alpacacore::vendor::zwo::ConnectionType::Network;
        info.host = "127.0.0.1";
        info.tcp_port = mount.port();
        info.response_timeout_ms = response_timeout_ms;
        if (!configured_site) {
            driver = alpacacore::vendor::zwo::create_zwo_telescope(0, info, driver_clock);
        } else {
            driver = alpacacore::vendor::zwo::create_zwo_telescope_with_site(0, info, -33.856784, 151.215297, 42.0,
                                                                             false, driver_clock);
        }
        alpacacore::vendor::zwo::seams_for_testing(*driver).goto_spawn.set(gotos.factory());
    }
    // A failed case can leave a caller blocked in a clock wait; advance until every caller has returned, so the
    // teardown never hangs on a future that waits for virtual time.
    ~Rig() {
        mount.release();
        disconnecting.release();
        for (auto& call : calls) {
            for (int i = 0; i < 600 && call.valid() && call.wait_for(10ms) != std::future_status::ready; ++i) {
                clock.advance(1min);
            }
        }
        destroy_driver();
    }
    // Runs a driver call on its own thread, and returns once that thread runs.
    std::future<void>& call(std::function<void()> fn) {
        calls.push_back(alpacacore::test::async_running(std::move(fn)));
        return calls.back();
    }
    // call() for a call that advance_until() then steps to its end: returns once the call waits on the clock or has
    // returned. Before its first wait the clock does not know the thread, and all the steps could pass without it.
    std::future<void>& call_on_clock(std::function<void()> fn) {
        calls.push_back(alpacacore::test::async_on_clock(clock, std::move(fn)));
        return calls.back();
    }
    void connect() {
        REQUIRE(mount.ok());
        driver->set_connected(true);
        REQUIRE(driver->get_connected());
        REQUIRE(clock.wait_for_waiters(1, kReal));  // the poll loop
    }
    // Advance virtual time, then let every woken waiter finish its step.
    void advance(std::chrono::nanoseconds d) {
        clock.advance(d);
        REQUIRE(clock.wait_for_woken_settled(kReal));
    }
    // A GOTO's setup thread pauses the poll loop until the mount has answered ":MS". Real time, not virtual,
    // decides when that happens (a wire event, not a driver timer): wait for it with the clock still, then step the
    // 50 ms paused poll until it reads status again.
    void await_poll_resumed() {
        REQUIRE(gotos.ended());
        await_next_poll();
    }
    // Steps the clock until the poll loop has read status once more. Alone, for a case that holds a GOTO's setup.
    void await_next_poll() {
        const int base = mount.count(":GU");
        for (int i = 0; i < 2000 && !mount.wait_for_count(":GU", base + 1, 1ms); ++i) advance(50ms);
        REQUIRE(mount.count(":GU") > base);
    }
    // step_until() for this rig's clock.
    void advance_until(const std::function<bool()>& done, std::chrono::nanoseconds step,
                       std::chrono::nanoseconds limit) {
        (void)alpacacore::test::step_until(clock, done, {.step = step, .limit = limit, .rendezvous = kReal});
    }
    // Another client's call finds the link silent past its bound. Runs on any thread, with no driver state lock held.
    void lose_link(std::chrono::nanoseconds silence = alpacacore::util::kLinkStalenessBound + 10s) {
        const std::lock_guard<std::mutex> lock(losing);
        clock.advance(silence);
        if (driver) static_cast<void>(driver->get_link_fault());
    }
    // Destroys the driver, which joins its threads. Every thread sees the loss from lose_link()'s advance on, so a
    // hook can still be about to use the driver: wait until it has.
    void destroy_driver() {
        std::unique_ptr<TelescopeDriver> doomed;
        {
            const std::lock_guard<std::mutex> lock(losing);
            doomed = std::move(driver);
        }
        doomed.reset();
    }
    // Starts a Disconnect on its own thread and holds it where Connected reads false and the rest is not reset yet,
    // until finish_disconnect(). Needs hold_disconnects() before the connect.
    void hold_disconnects() {
        alpacacore::vendor::zwo::seams_for_testing(*driver).stop_verify.set([this](std::string_view where) {
            if (where == "disconnecting") disconnecting.block();
        });
    }
    void start_disconnect() {
        call([this] { driver->set_connected(false); });
        static_cast<void>(disconnecting.wait_entered());
    }
    void finish_disconnect() {
        disconnecting.release();
        REQUIRE(calls.back().wait_for(kReal) == std::future_status::ready);
    }
    // A slot's thread factory: @p before runs first on the body's thread, @p at_first_now inside the body's first
    // now(), and body_returned turns true at its end.
    auto spawn_hooked(std::function<void()> before, std::function<void()> at_first_now = {}) {
        return [this, before = std::move(before), at_first_now = std::move(at_first_now)](std::function<void()> body) {
            return std::thread([this, before, at_first_now, body = std::move(body)] {
                if (before) before();
                if (at_first_now) driver_clock.arm(std::this_thread::get_id(), 1, at_first_now);
                body();
                body_returned.store(true);
            });
        };
    }
    // The poll loop's thread, the only one parked on an idle connected driver.
    std::thread::id poll_thread() {
        const auto parked = clock.waiter_threads();
        REQUIRE(parked.size() == 1);
        return *parked.begin();
    }
    // A caller blocked in a clock wait, besides @p others clock waiters (the poll loop; during a pulse also the
    // pulse worker).
    void wait_for_blocked_caller(std::size_t others = 1) { REQUIRE(clock.wait_for_waiters(others + 1, kReal)); }
};

template <class Future>
bool ready(Future& f, std::chrono::milliseconds real = 50ms) {
    return f.wait_for(real) == std::future_status::ready;
}

}  // namespace

TEST_CASE("ZWO telescope clock - connect retries the guide-rate read after 150 ms on the task clock",
          "[zwo][telescope][unit][clock]") {
    Rig rig;
    rig.mount.override_reply(":Ggr", "e1", 1);
    REQUIRE(rig.mount.ok());
    auto& connect = rig.call([&] { rig.driver->set_connected(true); });
    REQUIRE(rig.mount.wait_for_count(":Ggr", 1, kReal));
    REQUIRE(rig.clock.wait_for_waiters(1, kReal));
    CHECK_FALSE(ready(connect));
    rig.clock.advance(149ms);
    CHECK_FALSE(ready(connect));
    CHECK(rig.mount.count(":Ggr") == 1);
    rig.clock.advance(1ms);
    REQUIRE(ready(connect, kReal));
    connect.get();
    CHECK(rig.mount.count(":Ggr") == 2);
}

TEST_CASE("ZWO telescope clock - the poll loop reads status every 250 ms and the mount time every 30 s",
          "[zwo][telescope][unit][clock]") {
    Rig rig;
    rig.connect();
    rig.advance(250ms);
    const int status = rig.mount.count(":GU");
    rig.advance(249ms);
    CHECK(rig.mount.count(":GU") == status);
    rig.advance(1ms);
    CHECK(rig.mount.wait_for_count(":GU", status + 1, kReal));

    const int times = rig.mount.count(":GMTI");
    for (int i = 0; i < 5; ++i) rig.advance(5s);  // 25 s
    CHECK(rig.mount.count(":GMTI") == times);
    rig.advance(5s);  // 30 s since the poll loop started
    CHECK(rig.mount.wait_for_count(":GMTI", times + 1, kReal));
}

TEST_CASE("ZWO telescope clock - IsPulseGuiding holds for the pulse plus 500 ms and the poll pauses meanwhile",
          "[zwo][telescope][unit][clock]") {
    Rig rig;
    rig.connect();
    rig.driver->pulse_guide(0, 250);
    REQUIRE(rig.mount.wait_for_count(":Mg", 1, kReal));  // the worker stamped the pulse end at virtual time 0
    CHECK(rig.driver->get_is_pulse_guiding());
    rig.advance(749ms);
    CHECK(rig.driver->get_is_pulse_guiding());
    const int positions = rig.mount.count(":GD");
    rig.advance(1ms);
    CHECK_FALSE(rig.driver->get_is_pulse_guiding());
    CHECK(rig.mount.count(":GD") == positions);  // the poll stayed paused until the pulse ended
    // The pulse body's reconciliation read ran when its one 250 ms step wait ended; the poll resumes at its next
    // 50 ms check after the pulse end and reads the position (":GD").
    rig.advance(100ms);
    rig.advance(100ms);
    CHECK(rig.mount.wait_for_count(":GD", positions + 1, kReal));
}

TEST_CASE("ZWO telescope clock - a slew ends IsPulseGuiding at once", "[zwo][telescope][unit][clock]") {
    Rig rig;
    rig.connect();
    rig.driver->pulse_guide(0, 3000);
    REQUIRE(rig.mount.wait_for_count(":Mg", 1, kReal));
    CHECK(rig.driver->get_is_pulse_guiding());
    rig.driver->find_home();  // resets the pulse end to now; no virtual time passes
    CHECK_FALSE(rig.driver->get_is_pulse_guiding());
}

// open-astro#2094, #2263: a MoveAxis (stop or jog) ends the queued and running guide pulses on its own axis: after
// it no further ":Mg" on that axis is sent and IsPulseGuiding reads false.
// Falsified by: zwo_telescope_driver.cpp move_axis() not ending its own axis's pulses after fence_goto().
TEST_CASE("ZWO motion owner - MoveAxis ends a running guide pulse on its own axis (#2094, #2263)",
          "[zwo][telescope][unit][clock][motion-owner]") {
    const double rate = GENERATE(0.0, 1.0);
    const int axis = GENERATE(0, 1);
    CAPTURE(rate, axis);
    Rig rig;
    rig.connect();
    rig.driver->pulse_guide(axis == 0 ? 2 : 0, 3000);
    rig.driver->pulse_guide(axis == 0 ? 3 : 1, 500);  // queued behind the running pulse
    REQUIRE(rig.mount.wait_for_count(":Mg", 1, kReal));
    CHECK(rig.driver->get_is_pulse_guiding());
    rig.driver->move_axis(axis, rate);
    CHECK_FALSE(rig.driver->get_is_pulse_guiding());
    for (int i = 0; i < 10; ++i) rig.advance(500ms);
    CHECK(rig.mount.count(":Mg") == 1);
    if (rate != 0.0) rig.driver->move_axis(axis, 0.0);
}

// #2415: ZWO's MoveAxis stop is |rate| < 1e-9, strictly under. A rate of 1e-9 starts a jog; 1e-10 and the largest
// double under 1e-9 stop the axis. Green before and after the threshold moved into the gate limits; it pins that the
// move doesn't change where the stop starts.
// Falsified by: zwo_telescope_driver.cpp kCommandLimits.move_axis_stop_epsilon set to 1e-9 (1e-9 becomes a stop), or
// left at 0.0 once move_axis() decides the stop through util::check_move_axis() (1e-10 becomes a jog).
TEST_CASE("ZWO telescope - MoveAxis treats 1e-9 as a move and a smaller rate as a stop (#2415)",
          "[zwo][telescope][unit][clock][moveaxis]") {
    const double stop_rate = GENERATE(1e-10, -1e-10, std::nextafter(1e-9, 0.0));
    CAPTURE(stop_rate);
    Rig rig;
    rig.connect();
    rig.driver->move_axis(0, 1e-9);
    CHECK(rig.mount.count(":Me") == 1);
    CHECK(rig.mount.jogging());
    CHECK(rig.mount.count(":Qe") == 0);
    rig.driver->move_axis(0, stop_rate);
    CHECK(rig.mount.count(":Qe") == 1);
    CHECK_FALSE(rig.mount.jogging());
    CHECK(rig.mount.count(":Me") == 1);  // the stop started no jog
}

// #2263: a command owns only the axes it moves. A MoveAxis (stop or jog) on one axis leaves a guide pulse on the other
// axis running: IsPulseGuiding stays true, the pulse's second step still goes out, and its position offset is kept.
// Falsified by: zwo_telescope_driver.cpp move_axis() ending the pulses on both axes (kBothAxes in place of its own).
TEST_CASE("ZWO motion owner - MoveAxis on one axis leaves a pulse on the other axis running (#2263)",
          "[zwo][telescope][unit][clock][motion-owner]") {
    const double rate = GENERATE(0.0, 1.0);
    const int axis = GENERATE(0, 1);  // the MoveAxis axis; the pulse is on the other one
    CAPTURE(rate, axis);
    Rig rig;
    rig.connect();
    rig.advance(250ms);
    const int direction = axis == 0 ? 0 : 2;  // North (Dec) during an RA MoveAxis, East (RA) during a Dec one
    const std::string guide = axis == 0 ? ":Mgn" : ":Mge";
    rig.driver->pulse_guide(direction, 5000);  // two steps: 3000 ms, then 2000 ms
    REQUIRE(rig.mount.wait_for_count(guide, 1, kReal));
    const double guided = axis == 0 ? rig.driver->get_declination() : rig.driver->get_right_ascension();
    rig.driver->move_axis(axis, rate);
    CHECK(rig.driver->get_is_pulse_guiding());
    CHECK((axis == 0 ? rig.driver->get_declination() : rig.driver->get_right_ascension()) == guided);
    rig.wait_for_blocked_caller(rate != 0.0 ? 2 : 1);  // the drain waits out the first step, besides the poll loop and,
                                                       // for a jog, its cap body
    rig.advance(3000ms);
    CHECK(rig.mount.wait_for_count(guide, 2, kReal));  // the second step reached the mount
    CHECK(rig.driver->get_is_pulse_guiding());
    // The stop's tracking restore waits on the clock for the running pulse; the Rig advances until it returns.
    if (rate != 0.0) rig.call([&] { rig.driver->move_axis(axis, 0.0); });
}

// #2263: a MoveAxis on one axis waits only for a ":Mg" on its own axis (#2072). A North step held between its check
// and its send does not hold up an RA jog.
// Falsified by: zwo_telescope_driver.cpp end_pulses(): waiting for the sends in flight on both axes, so the RA jog
// waits for the held Dec ":Mg".
TEST_CASE("ZWO motion owner - MoveAxis does not wait for the other axis's guide pulse send (#2263)",
          "[zwo][telescope][unit][clock][motion-owner]") {
    alpacacore::test::Latch latch;
    std::atomic<int> sends{0};
    Rig rig;
    alpacacore::vendor::zwo::seams_for_testing(*rig.driver).goto_send.set([&](std::string_view name) {
        if (name == ":Mg" && sends.fetch_add(1) == 0) latch.block();
    });
    rig.connect();
    rig.driver->pulse_guide(0, 1000);
    REQUIRE(latch.wait_entered());
    auto& jog = rig.call([&] { rig.driver->move_axis(0, 1.0); });
    const bool returned = ready(jog, kReal);  // a rendezvous on the wire, within the latch's 20 s self-release
    latch.release();
    REQUIRE(ready(jog, kReal));
    jog.get();
    CHECK(returned);
    rig.call([&] { rig.driver->move_axis(0, 0.0); });  // its tracking restore waits on the clock for the Dec pulse
}

// #2263: the per-axis split. An East and a North pulse run at the same time, each on its own axis, rather than one
// after the other: both ":Mg" go out at once and IsPulseGuiding ends 500 ms after the longer one.
// Falsified by: zwo_telescope_driver.cpp pulse_guide() queueing every pulse on axis 0 (one drain for both axes), so
// the North pulse waits for the East one.
TEST_CASE("ZWO motion owner - an RA and a Dec pulse run at the same time (#2263)",
          "[zwo][telescope][unit][clock][motion-owner]") {
    Rig rig;
    rig.connect();
    rig.driver->pulse_guide(2, 1000);
    rig.driver->pulse_guide(0, 1000);
    CHECK(rig.mount.wait_for_count(":Mge", 1, kReal));
    CHECK(rig.mount.wait_for_count(":Mgn", 1, kReal));
    rig.advance(1499ms);
    CHECK(rig.driver->get_is_pulse_guiding());
    rig.advance(1ms);
    CHECK_FALSE(rig.driver->get_is_pulse_guiding());
}

// #2263: a pulse on one axis that ends while the other axis jogs reconciles only its own axis. The jogging axis reads
// the mount once the poll resumes, instead of the position it had when the pulse started.
// Falsified by: zwo_telescope_driver.cpp run_pulse_task(): rebasing both offsets against the cached position in the
// reconciliation, so the jogged RA reads its old value.
TEST_CASE("ZWO motion owner - a pulse ending during an other-axis jog leaves that axis reading the mount (#2263)",
          "[zwo][telescope][unit][clock][motion-owner]") {
    const bool jog_first = GENERATE(true, false);
    CAPTURE(jog_first);
    Rig rig;
    rig.connect();
    rig.advance(250ms);
    REQUIRE(rig.driver->get_right_ascension() == Catch::Approx(12.0).margin(1e-6));
    if (jog_first) rig.driver->move_axis(0, 1.0);
    rig.driver->pulse_guide(0, 1000);
    REQUIRE(rig.mount.wait_for_count(":Mgn", 1, kReal));
    if (!jog_first) rig.driver->move_axis(0, 1.0);
    rig.mount.set_position(13.0, 45.0);  // the jog moved RA
    rig.wait_for_blocked_caller(2);      // the drain waits out its step, besides the poll loop and the jog's cap body
    const int pairs = rig.mount.count(":GR");
    rig.advance(1000ms);
    REQUIRE(rig.mount.wait_for_count(":GR", pairs + 1, kReal));  // the drain's reconciliation read
    for (int i = 0; i < 4; ++i) rig.advance(250ms);              // the pulse window ends and the poll reads again
    CHECK(rig.driver->get_right_ascension() == Catch::Approx(13.0).margin(1e-6));
    rig.driver->move_axis(0, 0.0);
}

namespace {

// The slew, park and home commands the PulseGuide refusal covers (#2263).
void start_slew(TelescopeDriver& driver, const std::string& name) {
    if (name == "GOTO") driver.slew_to_coordinates_async(6.0, 30.0);
    if (name == "FindHome" || name == "FindHome, window closed") driver.find_home();
    if (name == "Park") driver.park();
}

}  // namespace

// #2263, ITelescopeV4: a PulseGuide while a slew, park or home runs is refused with InvalidOperation and changes
// nothing: no ":Mg", IsPulseGuiding false, the motion still runs and nothing stops it. A FindHome still counts once its
// 5 s slew window has closed, while the mount reports it moving.
// Falsified by: zwo_telescope_driver.cpp pulse_guide(): never taking the slew_running() refusal branch (GOTO and
// FindHome; a Park is already refused by the Tracking check, since Park sends ":Td"); for the closed-window leg,
// find_home() claiming without its home flag.
TEST_CASE("ZWO motion owner - PulseGuide during a slew, park or home is refused and changes nothing (#2263)",
          "[zwo][telescope][unit][clock][motion-owner]") {
    const std::string slew = GENERATE(as<std::string>{}, "GOTO", "FindHome", "FindHome, window closed", "Park");
    CAPTURE(slew);
    Rig rig("AM5");
    rig.connect();
    rig.mount.set_slew_duration(30s);
    start_slew(*rig.driver, slew);
    if (slew == "GOTO") {
        REQUIRE(rig.mount.wait_for_count(":MS", 1, kReal));
        rig.await_poll_resumed();
    }
    if (slew == "FindHome, window closed") {
        for (int i = 0; i < 24; ++i) rig.advance(250ms);  // 6 s: the window closed, the mount still homes
    }
    REQUIRE(rig.driver->get_slewing());
    const auto before = rig.mount.commands().size();
    require_alpaca_error([&] { rig.driver->pulse_guide(0, 1000); }, AlpacaError::InvalidOperation);
    CHECK_FALSE(rig.driver->get_is_pulse_guiding());
    for (int i = 0; i < 8; ++i) rig.advance(250ms);
    CHECK(rig.driver->get_slewing());
    CHECK(rig.mount.count(":Mg") == 0);
    const auto sent = rig.mount.commands();
    for (std::size_t i = before; i < sent.size(); ++i) {
        INFO("after the refusal: " << sent[i]);
        CHECK(sent[i].rfind(":Q", 0) != 0);
    }
}

namespace {

// The slew, park or home commands by their initiator seam name, for the claim-gap cases (#2263).
void start_slew_command(TelescopeDriver& driver, const std::string& name) {
    if (name == "SlewToTargetAsync") driver.slew_to_coordinates_async(6.0, 30.0);
    if (name == "FindHome") driver.find_home();
    if (name == "Park") driver.park();
}

}  // namespace

// #2263: a slew, park or home counts as running from its claim, not only once it has set its own state (goto_claim_,
// park_command_active_, the slew window). The initiator seam runs a PulseGuide in that gap, right after the claim:
// before Park's ":GU" and ":Td", before FindHome arms its window, and where a SlewAsync waits for initiator_mutex_. It
// is refused and no ":Mg" goes out.
// Falsified by: zwo_telescope_driver.cpp claim_slew() not counting the pending command, so
// slew_motion_running_locked() reads "not running" and finished() ends the claim.
TEST_CASE("ZWO motion owner - PulseGuide between a slew's claim and its own state is refused (#2263)",
          "[zwo][telescope][unit][clock][motion-owner]") {
    const std::string slew = GENERATE(as<std::string>{}, "SlewToTargetAsync", "FindHome", "Park");
    CAPTURE(slew);
    Rig rig("AM5");
    bool ran = false;  // the hook runs on the initiator's own thread
    int code = 0;
    alpacacore::vendor::zwo::seams_for_testing(*rig.driver).initiator.set([&](std::string_view name) {
        if (name != slew || ran) return;
        ran = true;
        try {
            rig.driver->pulse_guide(0, 1000);
        } catch (const AlpacaException& ex) {
            code = ex.error_code();
        }
    });
    rig.connect();
    rig.mount.set_slew_duration(30s);
    start_slew_command(*rig.driver, slew);
    CHECK(ran);
    CHECK(code == AlpacaError::InvalidOperation);
    CHECK_FALSE(rig.driver->get_is_pulse_guiding());
    for (int i = 0; i < 8; ++i) rig.advance(250ms);
    CHECK(rig.mount.count(":Mg") == 0);
}

// #2263: a slew, park or home whose call throws between its claim and its own state gives the claim up, so the next
// PulseGuide is accepted.
// Falsified by: zwo_telescope_driver.cpp PendingCommand ending only when its call returns (not on a throw), so
// every later PulseGuide is refused.
TEST_CASE("ZWO motion owner - a slew that throws after its claim leaves PulseGuide accepted (#2263)",
          "[zwo][telescope][unit][clock][motion-owner]") {
    const std::string slew = GENERATE(as<std::string>{}, "SlewToTargetAsync", "FindHome", "Park");
    CAPTURE(slew);
    Rig rig("AM5");
    alpacacore::vendor::zwo::seams_for_testing(*rig.driver).initiator.set([&](std::string_view name) {
        if (name == slew) throw std::runtime_error("seam");
    });
    rig.connect();
    CHECK_THROWS_AS(start_slew_command(*rig.driver, slew), std::runtime_error);
    REQUIRE_NOTHROW(rig.driver->pulse_guide(0, 1000));
    CHECK(rig.mount.wait_for_count(":Mgn", 1, kReal));
    CHECK(rig.driver->get_is_pulse_guiding());
}

// #2263: the slew, park or home claim ends with the motion on every exit path, so a PulseGuide is accepted again: a
// GOTO that landed, a GOTO the mount rejected, an AbortSlew, a FindHome that landed, and a jog that took an axis from
// a GOTO (a pulse on the other axis).
// Falsified by: zwo_telescope_driver.cpp pulse_guide(): removing the motion_owner_.finished() call, so the first slew
// keeps every later PulseGuide refused.
TEST_CASE("ZWO motion owner - PulseGuide is accepted once the slew, park or home has ended (#2263)",
          "[zwo][telescope][unit][clock][motion-owner]") {
    const std::string exit = GENERATE(as<std::string>{}, "landed", "rejected", "AbortSlew", "home landed", "jog");
    CAPTURE(exit);
    Rig rig("AM5");
    rig.connect();
    rig.mount.set_slew_duration(exit == "landed" || exit == "home landed" ? 1s : 30s);
    if (exit == "rejected") rig.mount.reject_goto("2");
    if (exit == "home landed") {
        rig.driver->find_home();
    } else {
        rig.driver->slew_to_coordinates_async(6.0, 30.0);
        REQUIRE(rig.mount.wait_for_count(":MS", 1, kReal));
        rig.await_poll_resumed();
    }
    if (exit == "rejected") {
        rig.advance(250ms);  // two poll cycles publish the idle mount
        rig.advance(250ms);
    }
    if (exit == "AbortSlew") rig.driver->abort_slew();
    if (exit == "jog") rig.driver->move_axis(0, 1.0);
    if (exit == "landed" || exit == "home landed") {
        rig.advance_until([&] { return !rig.driver->get_slewing(); }, 250ms, 10s);
        REQUIRE_FALSE(rig.driver->get_slewing());
    }
    REQUIRE_NOTHROW(rig.driver->pulse_guide(0, 1000));
    CHECK(rig.mount.wait_for_count(":Mgn", 1, kReal));
    CHECK(rig.driver->get_is_pulse_guiding());
    // The stop's tracking restore waits on the clock for the Dec pulse; the Rig advances until it returns.
    if (exit == "jog") rig.call([&] { rig.driver->move_axis(0, 0.0); });
}

// #2459: a jog that lands between a SlewAsync's claim and its initiator_mutex_ takes an axis from the slew claim. The
// pulse on the other axis is still refused there, and for the whole flight of the GOTO that call then starts (which
// holds no slew claim at all): the refusal reads the driver's own record, not only the claim.
// Falsified by: zwo_telescope_driver.cpp pulse_guide(): dropping the slew_commands_pending_ term from the refusal (the
// gap leg) or the own_goto_in_flight_locked() term (the flight leg).
TEST_CASE("ZWO motion owner - a jog in a GOTO's claim gap leaves PulseGuide refused while that GOTO runs (#2459)",
          "[zwo][telescope][unit][clock][motion-owner]") {
    const int jog_axis = GENERATE(0, 1);
    CAPTURE(jog_axis);
    const int direction = jog_axis == 0 ? 0 : 2;  // North during an RA jog, East during a Dec one
    Rig rig("AM5");
    bool ran = false;  // the hook runs on the slew's own thread, after its claim
    bool jogged = false;
    int code = 0;
    alpacacore::vendor::zwo::seams_for_testing(*rig.driver).initiator.set([&](std::string_view name) {
        if (name != "SlewToTargetAsync" || ran) return;
        ran = true;
        rig.driver->move_axis(jog_axis, 1.0);  // initiator_mutex_ is free: the slew takes it after this hook
        jogged = true;
        try {
            rig.driver->pulse_guide(direction, 1000);
        } catch (const AlpacaException& ex) {
            code = ex.error_code();
        }
    });
    rig.connect();
    rig.mount.set_slew_duration(30s);
    rig.driver->slew_to_coordinates_async(6.0, 30.0);
    REQUIRE(ran);
    REQUIRE(jogged);
    CHECK(code == AlpacaError::InvalidOperation);
    REQUIRE(rig.mount.wait_for_count(":MS", 1, kReal));
    rig.await_poll_resumed();
    REQUIRE(rig.driver->get_slewing());
    const auto before = rig.mount.commands().size();
    require_alpaca_error([&] { rig.driver->pulse_guide(direction, 1000); }, AlpacaError::InvalidOperation);
    CHECK_FALSE(rig.driver->get_is_pulse_guiding());
    for (int i = 0; i < 8; ++i) rig.advance(250ms);
    CHECK(rig.driver->get_slewing());
    CHECK(rig.mount.count(":Mg") == 0);
    const auto sent = rig.mount.commands();
    for (std::size_t i = before; i < sent.size(); ++i) {
        INFO("after the refusal: " << sent[i]);
        CHECK(sent[i].rfind(":Q", 0) != 0);
    }
    rig.driver->abort_slew();
}

// #2459, #2467 (maintainer, 2026-11-21: "A pulse on the axis that is jogging stays refused"): a PulseGuide on the axis
// a MoveAxis is driving is refused with InvalidOperation and changes nothing: no ":Mg", no stop, IsPulseGuiding false,
// the jog still runs.
// Falsified by: skipping the PulseGuide claim for a new drain.
TEST_CASE("ZWO motion owner - PulseGuide on the axis a MoveAxis is driving is refused and changes nothing (#2459)",
          "[zwo][telescope][unit][clock][motion-owner]") {
    const int axis = GENERATE(0, 1);
    CAPTURE(axis);
    const int direction = axis == 0 ? 2 : 0;        // East on RA, North on Dec
    const int other_direction = axis == 0 ? 0 : 2;  // North on Dec, East on RA
    const std::string guide = axis == 0 ? ":Mge" : ":Mgn";
    const std::string other_guide = axis == 0 ? ":Mgn" : ":Mge";
    Rig rig("AM5");
    rig.connect();
    rig.advance(250ms);
    rig.driver->move_axis(axis, 1.0);
    require_alpaca_error([&] { rig.driver->pulse_guide(direction, 1000); }, AlpacaError::InvalidOperation);
    CHECK_FALSE(rig.driver->get_is_pulse_guiding());
    for (int i = 0; i < 8; ++i) rig.advance(250ms);
    CHECK(rig.mount.count(":Mg") == 0);
    CHECK(rig.mount.count(":Q") == 0);  // nothing stopped the jog
    CHECK(rig.driver->get_slewing());
    REQUIRE_NOTHROW(rig.driver->pulse_guide(other_direction, 1000));  // the other axis is not refused
    CHECK(rig.mount.wait_for_count(other_guide, 1, kReal));
    CHECK(rig.mount.count(guide) == 0);
}

TEST_CASE("ZWO telescope clock - Tracking on waits for an in-flight pulse that ends within 1500 ms",
          "[zwo][telescope][unit][clock]") {
    Rig rig;
    rig.connect();
    rig.driver->pulse_guide(0, 3000);  // pauses the poll, so the cached Tracking state ages past 2 s
    REQUIRE(rig.mount.wait_for_count(":Mg", 1, kReal));
    for (int i = 0; i < 22; ++i) rig.advance(100ms);  // 2200 ms; the pulse ends at 3500 ms
    const int enables = rig.mount.count(":Te");
    auto& write = rig.call([&] { rig.driver->set_tracking(true); });
    rig.wait_for_blocked_caller(2);  // the poll loop and the pulse worker wait on the clock too
    CHECK_FALSE(ready(write));
    for (int i = 0; i < 12; ++i) rig.advance(100ms);  // 1200 ms into the wait
    CHECK_FALSE(ready(write));
    CHECK(rig.mount.count(":Te") == enables);
    for (int i = 0; i < 4 && !ready(write); ++i) rig.advance(100ms);  // the pulse ends 1300 ms in
    REQUIRE(ready(write, kReal));
    write.get();
    CHECK(rig.mount.count(":Te") == enables + 1);
}

// open-astro#1834 PIN: the Tracking-on wait sleeps to the pulse's exact end, not to the next 200 ms step: the pulse
// ends 1300 ms into the wait, so the write is done at 1300 ms, not 1400 ms.
// Falsified by: zwo_telescope_driver.cpp set_tracking() wait_for_pulse_completion: sleeping a fixed 200 ms step
// instead of min(remaining, 200 ms), so the write returns at 1400 ms.
TEST_CASE("ZWO telescope clock - Tracking on returns at the pulse end, not at the next 200 ms step (#1834 PIN)",
          "[zwo][telescope][unit][clock]") {
    Rig rig;
    rig.connect();
    rig.driver->pulse_guide(0, 3000);  // pauses the poll, so the cached Tracking state ages past 2 s
    REQUIRE(rig.mount.wait_for_count(":Mg", 1, kReal));
    for (int i = 0; i < 22; ++i) rig.advance(100ms);  // 2200 ms; the pulse ends at 3500 ms
    auto& write = rig.call([&] { rig.driver->set_tracking(true); });
    rig.wait_for_blocked_caller(2);                   // the poll loop and the pulse worker wait on the clock too
    for (int i = 0; i < 12; ++i) rig.advance(100ms);  // 1200 ms into the wait
    CHECK_FALSE(ready(write));
    rig.advance(100ms);  // 1300 ms: the pulse ends
    CHECK(ready(write, kReal));
}

TEST_CASE("ZWO telescope clock - Tracking on stops waiting for a longer pulse after 1500 ms",
          "[zwo][telescope][unit][clock]") {
    Rig rig;
    rig.connect();
    rig.driver->pulse_guide(0, 6000);  // ends at 6500 ms, past the wait's 1500 ms cap
    REQUIRE(rig.mount.wait_for_count(":Mg", 1, kReal));
    for (int i = 0; i < 22; ++i) rig.advance(100ms);  // 2200 ms: the cached Tracking state is older than 2 s
    const int enables = rig.mount.count(":Te");
    auto& write = rig.call([&] { rig.driver->set_tracking(true); });
    rig.wait_for_blocked_caller(2);  // the poll loop and the pulse worker wait on the clock too
    // The wait sleeps in 200 ms steps, so the cap lands on the first step at or after 1500 ms: 1600 ms.
    for (int i = 0; i < 14; ++i) rig.advance(100ms);  // 1400 ms into the wait
    CHECK_FALSE(ready(write));
    CHECK(rig.mount.count(":Te") == enables);
    rig.advance(100ms);
    rig.advance(100ms);  // 1600 ms
    REQUIRE(ready(write, kReal));
    write.get();
    CHECK(rig.mount.count(":Te") == enables + 1);
    CHECK(rig.driver->get_is_pulse_guiding());  // sent while the pulse was still running
}

TEST_CASE("ZWO telescope clock - SlewToCoordinates polls every 200 ms, then sleeps the settle time",
          "[zwo][telescope][unit][clock]") {
    Rig rig;
    rig.connect();
    rig.mount.set_slew_duration(6s);  // longer than the 5 s forced window
    rig.driver->set_slew_settle_time(3);
    const auto start = rig.clock.now();
    auto& slew = rig.call([&] { rig.driver->slew_to_coordinates(6.0, 30.0); });
    REQUIRE(rig.mount.wait_for_count(":MS", 1, kReal));
    rig.await_poll_resumed();
    rig.wait_for_blocked_caller();  // the wait loop's 200 ms sleep is a clock wait, not a host sleep
    std::chrono::milliseconds elapsed = 0ms;
    while (!ready(slew, 5ms) && elapsed < 12s) {
        rig.advance(50ms);
        elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(rig.clock.now() - start);
    }
    REQUIRE(ready(slew, kReal));
    slew.get();
    CHECK(elapsed >= 9000ms);  // 6 s slew + 3 s settle
    CHECK(elapsed <= 9800ms);  // plus the poll and 200 ms granularity
}

// #2408 (#2396 AB-8): the poll loop's slew bound stops the GOTO at 15 minutes, and the synchronous wait reports that
// stop.
TEST_CASE("ZWO telescope clock - a synchronous slew that never settles is stopped at 15 minutes",
          "[zwo][telescope][unit][clock]") {
    Rig rig;
    rig.connect();
    rig.mount.set_slew_duration(60min);  // the mount reports slewing for the whole 15 minutes
    const auto start = rig.clock.now();
    auto& slew = rig.call([&] { rig.driver->slew_to_coordinates(6.0, 30.0); });
    REQUIRE(rig.mount.wait_for_count(":MS", 1, kReal));
    rig.await_poll_resumed();
    rig.wait_for_blocked_caller();
    // Steps stay under the 5 s snapshot age so the poll keeps the frame fresh (a coarser step lets the wait time out
    // early).
    for (auto left = 899s - (rig.clock.now() - start); left > 0s; left = 899s - (rig.clock.now() - start)) {
        rig.advance(std::min<std::chrono::nanoseconds>(4s, left));
    }
    CHECK_FALSE(ready(slew));
    // The poll's own 250 ms step, so the bound's stop is verified (two still reads 500 ms apart) in its first round.
    rig.advance_until([&] { return ready(slew); }, 250ms, 3s);
    REQUIRE(ready(slew, kReal));
    try {
        slew.get();
        FAIL("the synchronous slew returned instead of timing out");
    } catch (const AlpacaException& e) {
        CHECK(e.error_code() == AlpacaError::DriverException);
        CHECK(std::string(e.what()).find("did not end within 15 min; the driver stopped it") != std::string::npos);
    }
    CHECK(rig.mount.count(":Q") == 1);
}

// #3921: the blocking slew reports on its own GOTO, not on whatever Slewing reads. Another client's command, or a new
// session, ends the wait with an error, during the settle time too.
TEST_CASE("ZWO telescope clock - a blocking slew that another command or session ended is an error",
          "[zwo][telescope][unit][clock]") {
    const std::string ended_by = GENERATE("reconnect", "AbortSlew", "slew", "Park");
    const bool settling = GENERATE(false, true);
    CAPTURE(ended_by, settling);
    Rig rig;
    rig.connect();
    rig.driver->set_slew_settle_time(settling ? 30 : 0);
    rig.mount.set_slew_duration(settling ? 1s : 60s);
    auto& slew = rig.call([&] { rig.driver->slew_to_coordinates(6.0, 30.0); });
    REQUIRE(rig.mount.wait_for_count(":MS", 1, kReal));
    rig.await_poll_resumed();
    rig.wait_for_blocked_caller();
    for (int i = 0; i < 16; ++i) rig.advance(250ms);
    REQUIRE(rig.mount.slewing() != settling);
    REQUIRE_FALSE(ready(slew));
    rig.mount.set_slew_duration(1s);
    if (ended_by == "reconnect") {
        rig.driver->set_connected(false);
        rig.driver->set_connected(true);
        rig.driver->abort_slew();  // the mount is at rest when the wait looks again
    } else if (ended_by == "AbortSlew") {
        rig.driver->abort_slew();
    } else if (ended_by == "slew") {
        rig.driver->slew_to_coordinates_async(7.0, 35.0);
        REQUIRE(rig.mount.wait_for_count(":MS", 2, kReal));
        rig.await_poll_resumed();
    } else {
        rig.driver->park();
    }
    rig.advance_until([&] { return ready(slew, 2ms); }, 100ms, 5s);  // within the settle time
    REQUIRE(ready(slew, kReal));
    require_alpaca_error([&] { slew.get(); },
                         ended_by == "reconnect" ? AlpacaError::NotConnected : AlpacaError::InvalidOperation);
}

// #3909, #3921: the settle time belongs to the GOTO that landed. A command that is refused, cannot be sent or moves
// nothing leaves it, and the blocking slew waits it out once.
TEST_CASE("ZWO telescope clock - a command that moves nothing leaves the settle time of a GOTO",
          "[zwo][telescope][unit][clock]") {
    const std::string command = GENERATE("AbortSlew", "Unpark", "slew");
    CAPTURE(command);
    Rig rig;
    rig.connect();
    rig.driver->set_slew_settle_time(20);
    rig.mount.set_slew_duration(1s);
    const auto start = rig.clock.now();
    auto& slew = rig.call([&] { rig.driver->slew_to_coordinates(6.0, 30.0); });
    REQUIRE(rig.mount.wait_for_count(":MS", 1, kReal));
    rig.await_poll_resumed();
    rig.wait_for_blocked_caller();
    for (int i = 0; i < 16; ++i) rig.advance(250ms);
    REQUIRE_FALSE(rig.mount.slewing());
    REQUIRE(rig.driver->get_slewing());
    if (command == "AbortSlew") {
        const alpacacore::test::FailedZwoSend fail(":Q#");
        require_alpaca_error([&] { rig.driver->abort_slew(); }, AlpacaError::DriverException);
    } else if (command == "Unpark") {
        rig.driver->unpark();
    } else {
        rig.mount.reject_goto("e5", 1);
        rig.driver->slew_to_coordinates_async(7.0, 35.0);
        REQUIRE(rig.mount.wait_for_count(":MS", 2, kReal));
        rig.await_poll_resumed();
    }
    while (rig.clock.now() - start < 19s) rig.advance(250ms);
    CHECK_FALSE(ready(slew));
    if (command != "slew") CHECK(rig.driver->get_slewing());  // else it raises the refusal
    rig.advance_until([&] { return ready(slew, 2ms); }, 100ms, 5s);
    REQUIRE(ready(slew, kReal));
    CHECK_NOTHROW(slew.get());
    CHECK(rig.clock.now() - start < 23s);
    if (command != "slew") CHECK_FALSE(rig.driver->get_slewing());
}

// #3921: a refused retarget leaves the first GOTO running, so its blocking caller waits on and learns that it landed.
TEST_CASE("ZWO telescope clock - a blocking slew outlasts another client's refused slew",
          "[zwo][telescope][unit][clock]") {
    Rig rig;
    rig.connect();
    rig.mount.set_slew_duration(20s);
    auto& slew = rig.call_on_clock([&] { rig.driver->slew_to_coordinates(6.0, 30.0); });
    REQUIRE(rig.mount.wait_for_count(":MS", 1, kReal));
    rig.await_poll_resumed();
    rig.wait_for_blocked_caller();
    rig.mount.reject_goto("e5", 1);
    rig.driver->slew_to_coordinates_async(7.0, 35.0);
    REQUIRE(rig.mount.wait_for_count(":MS", 2, kReal));
    rig.await_poll_resumed();
    CHECK_FALSE(ready(slew));
    rig.advance_until([&] { return ready(slew, 2ms); }, 250ms, 40s);
    REQUIRE(ready(slew, kReal));
    CHECK_NOTHROW(slew.get());
    CHECK_FALSE(rig.mount.slewing());
}

// #3921: and when that first GOTO fails, its caller gets its own error, which Slewing raises too.
TEST_CASE("ZWO telescope clock - a blocking slew that fails after another client's refused slew raises its own error",
          "[zwo][telescope][unit][clock]") {
    const bool overdue = GENERATE(false, true);
    CAPTURE(overdue);
    const std::string expected = overdue ? "did not end within 15 min" : "arcsec from the target";
    Rig rig;
    rig.connect();
    rig.mount.set_slew_duration(overdue ? 60min : 20s);
    rig.mount.set_land_short_by(3600.0);
    auto& slew = rig.call_on_clock([&] { rig.driver->slew_to_coordinates(6.0, 30.0); });
    REQUIRE(rig.mount.wait_for_count(":MS", 1, kReal));
    rig.await_poll_resumed();
    rig.wait_for_blocked_caller();
    rig.mount.reject_goto("e5", 1);
    rig.driver->slew_to_coordinates_async(7.0, 35.0);
    REQUIRE(rig.mount.wait_for_count(":MS", 2, kReal));
    rig.await_poll_resumed();
    if (overdue) {
        for (int i = 0; i < 200; ++i) rig.advance(4s);
        REQUIRE_FALSE(ready(slew));
    }
    rig.advance_until([&] { return ready(slew, 2ms); }, 250ms, overdue ? 160s : 40s);
    REQUIRE(ready(slew, kReal));
    std::string reason;
    CHECK(alpacacore::test::error_code_of([&] { slew.get(); }, &reason) == AlpacaError::DriverException);
    CHECK(reason.find(expected) != std::string::npos);
    reason.clear();
    CHECK(alpacacore::test::error_code_of([&] { (void)rig.driver->get_slewing(); }, &reason) ==
          AlpacaError::DriverException);
    CHECK(reason.find(expected) != std::string::npos);
}

// #3921: a GOTO the mount did not confirm fails its caller at once, and is watched until the mount is at rest.
TEST_CASE("ZWO telescope clock - a blocking slew the mount did not confirm fails at once",
          "[zwo][telescope][unit][clock]") {
    const bool missed = GENERATE(false, true);  // the mount misses the ":Q", and runs on to the time limit
    CAPTURE(missed);
    Rig rig;
    rig.connect();
    rig.mount.set_slew_duration(60min);
    rig.mount.ignore_stops(missed ? 1 : 0);
    rig.mount.answer_started_goto("N/A");
    auto& slew = rig.call_on_clock([&] { rig.driver->slew_to_coordinates(6.0, 30.0); });
    REQUIRE(rig.mount.wait_for_count(":Q", 1, kReal));
    rig.await_poll_resumed();
    rig.advance_until([&] { return ready(slew, 2ms); }, 250ms, 5s);
    REQUIRE(ready(slew, kReal));
    std::string reason;
    CHECK(alpacacore::test::error_code_of([&] { slew.get(); }, &reason) == AlpacaError::DriverException);
    CHECK(reason.find("GOTO not confirmed") != std::string::npos);
    if (!missed) {
        rig.advance(250ms);
        CHECK_NOTHROW(rig.driver->set_site_latitude(12.0));  // at rest: the poll ended the watch
        CHECK_NOTHROW(rig.driver->pulse_guide(0, 100));
    }
    for (int i = 0; i < 200; ++i) rig.advance(4s);
    for (int i = 0; i < 480; ++i) rig.advance(250ms);  // past the time limit, in the poll's own steps
    CHECK_FALSE(rig.mount.slewing());
    CHECK(rig.mount.count(":Q") == (missed ? 2 : 1));
    // The time limit's text replaces the first error only when the mount did run that long.
    CHECK(alpacacore::test::error_code_of([&] { (void)rig.driver->get_slewing(); }, &reason) ==
          AlpacaError::DriverException);
    CHECK((reason.find("did not end within 15 min") != std::string::npos) == missed);
    CHECK((reason.find("GOTO not confirmed") != std::string::npos) != missed);
}

// #3921: a Sync ends a GOTO it stopped, or one that landed before the driver saw it. The new coordinates are not a
// missed target.
TEST_CASE("ZWO telescope clock - a Sync after a GOTO is not a failed landing", "[zwo][telescope][unit][clock]") {
    const bool stopped_by_sync = GENERATE(false, true);
    CAPTURE(stopped_by_sync);
    Rig rig;
    rig.connect();
    rig.mount.set_slew_duration(stopped_by_sync ? 60s : 1s);
    rig.mount.set_sync_applies(true);
    rig.driver->slew_to_coordinates_async(6.0, 30.0);
    REQUIRE(rig.mount.wait_for_count(":MS", 1, kReal));
    rig.await_poll_resumed();
    if (stopped_by_sync) {
        rig.mount.override_reply(":SMMC", "e4", 1);
    } else {
        rig.mount.set_slew_duration(0s);
        rig.driver->slew_to_coordinates_async(6.0, 30.0);  // at rest at once, and no poll yet
        REQUIRE(rig.mount.wait_for_count(":MS", 2, kReal));
        REQUIRE_NOTHROW(rig.driver->command_string(":GVP", false));
    }
    const double ra = rig.mount.ra_hours();
    const double dec = rig.mount.dec_degrees();
    auto& sync = rig.call_on_clock([&] { rig.driver->sync_to_coordinates(ra, dec + 2.0); });
    rig.advance_until([&] { return ready(sync, 2ms); }, 50ms, 10s);
    REQUIRE(ready(sync, kReal));
    REQUIRE_NOTHROW(sync.get());
    for (int i = 0; i < 24; ++i) rig.advance(250ms);
    CHECK_FALSE(rig.mount.slewing());
    bool slewing = true;
    CHECK_NOTHROW(slewing = rig.driver->get_slewing());
    CHECK_FALSE(slewing);
}

// A command that ends a GOTO is on the wire, and the driver has not noted its result yet. A poll that reads the mount
// at rest there must not compare the position with the target of that GOTO.
TEST_CASE("ZWO telescope clock - a poll right after a command that ends a GOTO is not a failed landing",
          "[zwo][telescope][unit][clock]") {
    const std::string window =
        GENERATE("Sync stopped", "Sync sent", "MoveAxis stopped", "MoveAxis sent", "FindHome sent", "Park sent");
    CAPTURE(window);
    Rig rig;
    rig.connect();
    rig.mount.set_slew_duration(60s);
    rig.mount.set_sync_applies(true);
    rig.driver->slew_to_coordinates_async(6.0, 30.0);
    REQUIRE(rig.mount.wait_for_count(":MS", 1, kReal));
    rig.await_poll_resumed();
    if (window == "Sync stopped") rig.mount.override_reply(":SMMC", "e4", 1);
    alpacacore::test::Latch gap;
    alpacacore::vendor::zwo::seams_for_testing(*rig.driver).initiator.set([&](std::string_view where) {
        if (where == window) gap.block();
    });
    const double ra = rig.mount.ra_hours();
    const double dec = rig.mount.dec_degrees();
    std::promise<std::thread::id> caller;
    auto& command = rig.call([&] {
        caller.set_value(std::this_thread::get_id());
        if (window == "MoveAxis stopped") {
            rig.driver->move_axis(0, 0.0);
        } else if (window == "MoveAxis sent") {
            rig.driver->move_axis(0, 1.0);
        } else if (window == "FindHome sent") {
            rig.driver->find_home();
        } else if (window == "Park sent") {
            rig.driver->park();
        } else {
            rig.driver->sync_to_coordinates(ra, dec + 2.0);
        }
    });
    REQUIRE(gap.wait_entered());
    rig.mount.override_reply(":GU", "NG");              // at rest and tracking
    for (int i = 0; i < 2; ++i) rig.await_next_poll();  // the second status read ends the first poll
    CHECK_NOTHROW(rig.driver->get_slewing());
    gap.release();
    const auto returned = [&] { return ready(command, 0ms); };
    REQUIRE(alpacacore::test::wait_for_caller(rig.clock, caller.get_future().get(), returned));
    rig.advance_until(returned, 50ms, 10s);
    REQUIRE(ready(command, kReal));
    REQUIRE_NOTHROW(command.get());
    CHECK_NOTHROW(rig.driver->get_slewing());
    if (window == "MoveAxis sent" || window == "FindHome sent" || window == "Park sent") return;
    for (int i = 0; i < 24; ++i) rig.advance(250ms);
    bool slewing = true;
    CHECK_NOTHROW(slewing = rig.driver->get_slewing());
    CHECK_FALSE(slewing);
}

// The same for a retarget whose claim another command took while its ":MS" was on the wire: the poll runs again, and
// the target it knows is still the one of the GOTO before.
TEST_CASE("ZWO telescope clock - a poll right after a retarget's :MS does not judge the GOTO it replaced",
          "[zwo][telescope][unit][clock]") {
    Rig rig;
    rig.connect();
    rig.mount.set_slew_duration(60s);
    rig.driver->slew_to_coordinates_async(6.0, 30.0);
    REQUIRE(rig.mount.wait_for_count(":MS", 1, kReal));
    rig.await_poll_resumed();
    alpacacore::test::Latch accepted;
    alpacacore::test::Latch fenced;  // open from the start: it only tells that the Unpark waits for the ":MS"
    fenced.release();
    auto& seams = alpacacore::vendor::zwo::seams_for_testing(*rig.driver);
    seams.goto_send.set([&](std::string_view where) {
        if (where == ":MS accepted") accepted.block();
    });
    seams.initiator.set([&](std::string_view where) {
        if (where == "fence waits") fenced.block();
    });
    rig.driver->slew_to_coordinates_async(7.0, 35.0);
    REQUIRE(accepted.wait_entered());
    auto& unpark = rig.call([&] { rig.driver->unpark(); });
    REQUIRE(fenced.wait_entered());
    rig.mount.override_reply(":GU", "NG");
    for (int i = 0; i < 2; ++i) rig.await_next_poll();
    CHECK_NOTHROW(rig.driver->get_slewing());
    rig.mount.override_reply(":GU", "", 0);
    accepted.release();
    REQUIRE(ready(unpark, kReal));
    REQUIRE_NOTHROW(unpark.get());
    bool slewing = false;
    CHECK_NOTHROW(slewing = rig.driver->get_slewing());
    CHECK(slewing);
}

TEST_CASE("ZWO telescope clock - a sync refused while the mount settles retries after 200 ms",
          "[zwo][telescope][unit][clock]") {
    Rig rig;
    rig.connect();
    rig.mount.override_reply(":SMMC", "e4", 1);
    auto& sync = rig.call([&] { rig.driver->sync_to_coordinates(12.0, 46.0); });
    REQUIRE(rig.mount.wait_for_count(":SMMC", 1, kReal));
    rig.wait_for_blocked_caller();
    rig.advance(199ms);
    CHECK(rig.mount.count(":SMMC") == 1);
    rig.advance(1ms);
    REQUIRE(ready(sync, kReal));
    sync.get();
    CHECK(rig.mount.count(":SMMC") == 2);
}

TEST_CASE("ZWO telescope clock - a Sync whose own stop ends a MoveAxis leaves Slewing false (#3905)",
          "[zwo][telescope][unit][clock][moveaxis]") {
    Rig rig;
    rig.mount.set_position(12.0, 45.0);
    rig.connect();
    rig.driver->move_axis(0, 1.0);
    REQUIRE(rig.mount.jogging());
    rig.mount.override_reply(":SMMC", "e4", 1);  // the mount refuses a Sync while it moves
    auto& sync = rig.call([&] { rig.driver->sync_to_coordinates(12.0, 46.0); });
    REQUIRE(rig.mount.wait_for_count(":Q", 1, kReal));
    rig.wait_for_blocked_caller(2);  // the Sync, besides the poll loop and the jog's cap body
    for (int n = 0; n < 5 && !ready(sync, 100ms); ++n) rig.advance(200ms);  // until a poll shows the mount at rest
    REQUIRE(ready(sync, kReal));
    sync.get();
    CHECK_FALSE(rig.mount.jogging());
    CHECK_FALSE(rig.driver->get_slewing());
}

TEST_CASE("ZWO telescope clock - a MoveAxis renewal that fails leaves the jog its cap (#3905)",
          "[zwo][telescope][unit][clock][moveaxis]") {
    Rig rig;
    rig.connect();
    rig.driver->move_axis(0, 1.0);
    alpacacore::vendor::zwo::seams_for_testing(*rig.driver).goto_send.set([](std::string_view name) {
        if (name == ":Rv") throw AlpacaException("no reply", AlpacaError::DriverException);
    });
    REQUIRE_THROWS(rig.driver->move_axis(0, 2.0));
    REQUIRE(rig.mount.jogging());
    REQUIRE(rig.driver->get_slewing());
    REQUIRE(rig.clock.wait_for_waiters(2, kReal));  // the poll loop and the cap body
    for (int n = 0; n < 62; ++n) rig.advance(1s);
    CHECK_FALSE(rig.mount.jogging());
}

// No thread for the new cap: the jog that still runs would have no bound, so it is stopped. The client gets the error
// of its own command.
TEST_CASE("ZWO telescope clock - a failed MoveAxis renewal whose cap cannot start stops the jog (#3905)",
          "[zwo][telescope][unit][clock][moveaxis]") {
    Rig rig;
    rig.connect();
    rig.driver->move_axis(0, 1.0);
    REQUIRE(rig.mount.jogging());
    auto& seams = alpacacore::vendor::zwo::seams_for_testing(*rig.driver);
    seams.goto_send.set([](std::string_view name) {
        if (name == ":Rv") throw AlpacaException("no reply", AlpacaError::DriverException);
    });
    seams.move_axis_cap_spawn.set([](const std::function<void()>&) -> std::thread {
        throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
    });
    std::string message;
    CHECK(alpacacore::test::error_code_of([&] { rig.driver->move_axis(0, 2.0); }, &message) ==
          AlpacaError::DriverException);
    CHECK(message == "no reply");
    CHECK(rig.mount.wait_for_count(":Qe", 1, kReal));
    CHECK_FALSE(rig.mount.jogging());
}

// #2856, #3905: the axis is stopped by the driver, so its MoveAxis ends in the lease book too.
// Falsified by: zwo_telescope_driver.cpp stop_refused_cap() without its note_axis_stopped().
TEST_CASE("ZWO telescope clock - a MoveAxis renewal whose cap cannot start ends the lease book's MoveAxis (#3905)",
          "[zwo][telescope][unit][clock][moveaxis][move-axis-lease]") {
    Rig rig;
    rig.connect();
    auto& book = rig.driver->move_axis_leases();
    rig.driver->move_axis(0, 1.0);
    book.note_move_axis("client-1", 0, 1.0, std::chrono::steady_clock::now(), book.generation());
    alpacacore::vendor::zwo::seams_for_testing(*rig.driver)
        .move_axis_cap_spawn.set([](std::function<void()>) -> std::thread {
            throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
        });
    CHECK(alpacacore::test::error_code_of([&] { rig.driver->move_axis(0, 2.0); }) == AlpacaError::DriverException);
    CHECK_FALSE(rig.mount.jogging());
    CHECK_FALSE(book.move_axis_running());
}

// The stop of the jog cannot be sent, so no GOTO goes out over it. The jog keeps Slewing and its cap, and the status
// poll runs on.
TEST_CASE("ZWO telescope clock - a slew that cannot stop the running MoveAxis sends no GOTO (#3905)",
          "[zwo][telescope][unit][clock][moveaxis]") {
    Rig rig;
    rig.connect();
    rig.driver->move_axis(0, 1.0);
    REQUIRE(rig.mount.jogging());
    {
        const alpacacore::test::FailedZwoSend fail(":Qe#");
        CHECK(alpacacore::test::error_code_of([&] { rig.driver->slew_to_coordinates_async(6.0, 30.0); }) != 0);
    }
    rig.await_poll_resumed();
    CHECK(rig.mount.count(":MS") == 0);
    CHECK(rig.mount.jogging());
    CHECK(rig.driver->get_slewing());
    REQUIRE(rig.clock.wait_for_waiters(2, kReal));  // the poll loop and the cap body
    for (int n = 0; n < 62 && rig.mount.jogging(); ++n) rig.advance(1s);
    CHECK_FALSE(rig.mount.jogging());
}

// A stop that is not sent leaves the axis turning: the jog keeps Slewing and its cap, and the cap stops it.
TEST_CASE("ZWO telescope clock - a stop that cannot be sent leaves the MoveAxis its cap (#3905)",
          "[zwo][telescope][unit][clock][moveaxis]") {
    Rig rig;
    rig.connect();
    rig.driver->move_axis(0, 1.0);
    REQUIRE(rig.mount.jogging());
    SECTION("AbortSlew") {
        const alpacacore::test::FailedZwoSend fail(":Q#");
        CHECK(alpacacore::test::error_code_of([&] { rig.driver->abort_slew(); }) != 0);
    }
    SECTION("MoveAxis at rate 0") {
        const alpacacore::test::FailedZwoSend fail(":Qe#");
        CHECK(alpacacore::test::error_code_of([&] { rig.driver->move_axis(0, 0.0); }) != 0);
    }
    CHECK(rig.mount.jogging());
    CHECK(rig.driver->get_slewing());
    REQUIRE(rig.clock.wait_for_waiters(2, kReal));  // the poll loop and the cap body
    for (int n = 0; n < 62 && rig.mount.jogging(); ++n) rig.advance(1s);
    CHECK_FALSE(rig.mount.jogging());
}

// The ":Q" of the Sync is blind. With every status read failing, nothing says that the axis stopped.
TEST_CASE("ZWO telescope clock - a Sync that cannot read the stop of a MoveAxis keeps Slewing (#3905)",
          "[zwo][telescope][unit][clock][moveaxis]") {
    Rig rig;
    rig.mount.set_position(12.0, 45.0);
    rig.connect();
    rig.driver->move_axis(0, 1.0);
    rig.mount.override_reply(":SMMC", "e4", 1);  // the mount refuses a Sync while it moves
    rig.mount.override_reply(":GU", "e1");       // and answers every status read with an error
    auto& sync = rig.call_on_clock([&] { rig.driver->sync_to_coordinates(12.0, 46.0); });
    REQUIRE(rig.mount.wait_for_count(":Q", 1, kReal));
    rig.advance_until([&] { return ready(sync, 0ms); }, 200ms, 5s);
    REQUIRE(ready(sync, kReal));
    sync.get();
    CHECK(rig.mount.count(":SMMC") == 2);
    rig.mount.override_reply(":GU", "", 0);  // the reads work again
    rig.await_poll_resumed();
    rig.advance(250ms);
    CHECK(rig.driver->get_slewing());
}

// #2856, #3905: the Sync's stop ends the MoveAxis in the lease book too. Else the lease runs out later and stops an
// axis that only a guide pulse moves.
// Falsified by: zwo_telescope_driver.cpp end_jogs_sync_stopped() without its note_axis_stopped().
TEST_CASE("ZWO telescope clock - a Sync whose own stop ends a MoveAxis ends it in the lease book (#3905)",
          "[zwo][telescope][unit][clock][moveaxis][move-axis-lease]") {
    Rig rig;
    rig.mount.set_position(12.0, 45.0);
    rig.mount.set_tracking(true);
    rig.connect();
    auto& book = rig.driver->move_axis_leases();
    REQUIRE(book.set_lease("client-1", 10));
    const auto noted = std::chrono::steady_clock::now();
    rig.driver->move_axis(0, 1.0);
    book.note_move_axis("client-1", 0, 1.0, noted, book.generation());  // as the moveaxis route notes it
    rig.mount.override_reply(":SMMC", "e4", 1);                         // the mount refuses a Sync while it moves
    auto& sync = rig.call([&] { rig.driver->sync_to_coordinates(12.0, 46.0); });
    REQUIRE(rig.mount.wait_for_count(":Q", 1, kReal));
    rig.wait_for_blocked_caller(2);  // the Sync, besides the poll loop and the jog's cap body
    for (int n = 0; n < 5 && !ready(sync, 100ms); ++n) rig.advance(200ms);  // until a poll shows the mount at rest
    REQUIRE(ready(sync, kReal));
    sync.get();
    CHECK_FALSE(book.move_axis_running());
    rig.driver->pulse_guide(2, 5000);  // East, on the axis that the MoveAxis moved
    REQUIRE(rig.driver->get_is_pulse_guiding());
    CHECK(rig.driver->stop_expired_move_axis_leases(noted + 11s) == 0);
    CHECK(rig.driver->get_is_pulse_guiding());
}

// The time limit of the MoveAxis comes due while the Sync waits for its stop, and a PulseGuide on the other axis comes
// while the Sync waits for the time limit's stop to leave the wire. The Sync then ends no jog, so the time limit must
// still end this one.
// Falsified by: zwo_telescope_driver.cpp end_jogs_sync_stopped() cancelling the caps before it waits for a cap stop.
TEST_CASE("ZWO telescope clock - a Sync that a newer command overtakes leaves the MoveAxis its limit (#3905)",
          "[zwo][telescope][unit][clock][moveaxis]") {
    alpacacore::test::Latch latch;
    std::atomic<int> cap_stops{0};
    std::promise<void> sync_waits;
    std::atomic<bool> waited{false};
    Rig rig;
    alpacacore::vendor::zwo::seams_for_testing(*rig.driver).goto_send.set([&](std::string_view name) {
        if (name == ":Qe" && cap_stops.fetch_add(1) == 0) latch.block();
    });
    alpacacore::vendor::zwo::seams_for_testing(*rig.driver).initiator.set([&](std::string_view where) {
        if (where == "Sync waits" && !waited.exchange(true)) sync_waits.set_value();
    });
    rig.mount.set_position(12.0, 45.0);
    rig.connect();
    rig.driver->move_axis(0, 1.0);
    REQUIRE(rig.mount.jogging());
    REQUIRE(rig.clock.wait_for_waiters(2, kReal));  // the poll loop and the cap body
    for (int n = 0; n < 59; ++n) rig.advance(1s);
    rig.advance(800ms);                          // 200 ms before the 60 s limit
    rig.mount.override_reply(":SMMC", "e4", 1);  // the mount refuses a Sync while it moves
    auto& sync = rig.call([&] {
        try {
            rig.driver->sync_to_coordinates(12.0, 46.0);
        } catch (const std::exception&) {  // NOLINT(bugprone-empty-catch): superseded by the PulseGuide below
        }
    });
    REQUIRE(rig.mount.wait_for_count(":Q", 1, kReal));
    rig.wait_for_blocked_caller(2);  // the Sync, besides the poll loop and the jog's cap body
    rig.mount.hold_reply(":GU");     // the Sync's read of the stop waits, so the time limit's stop is counted first
    rig.clock.advance(200ms);
    REQUIRE(latch.wait_entered());  // the time limit's stop is past its gate
    REQUIRE(rig.mount.wait_until_held(kReal));
    rig.mount.release();
    REQUIRE(sync_waits.get_future().wait_for(kReal) == std::future_status::ready);
    rig.driver->pulse_guide(0, 100);  // North, on the other axis: a command newer than the Sync
    latch.release();
    for (int n = 0; n < 40 && !ready(sync, 50ms); ++n) rig.clock.advance(200ms);
    REQUIRE(ready(sync, kReal));
    sync.get();
    REQUIRE(rig.clock.wait_for_woken_settled(kReal));
    CHECK_FALSE(rig.mount.jogging());
    // The time limit stopped the axis and says so. Without it the jog flag would stay with nothing to end it.
    std::string text;
    for (int n = 0; n < 40 && text.empty(); ++n) {
        rig.advance(250ms);
        alpacacore::test::error_code_of([&] { (void)rig.driver->get_slewing(); }, &text);
    }
    CHECK(text.find("the driver stopped it") != std::string::npos);
}

// #3905, #3921: a client can renew its MoveAxis after the first one was stopped and before Tracking is back. The
// renewal must not take the Tracking that the first jog dropped as the state before the MoveAxis. A client Tracking
// write in that gap is newer than both.
// Falsified by: zwo_telescope_driver.cpp end_jogs_sync_stopped() without begin_tracking_restore_locked().
TEST_CASE("ZWO telescope clock - a MoveAxis during the Tracking restore of a Sync keeps the saved Tracking (#3905)",
          "[zwo][telescope][unit][clock][moveaxis]") {
    const bool client_write = GENERATE(false, true);
    CAPTURE(client_write);
    std::atomic<int> renewals{0};
    Rig rig;
    alpacacore::vendor::zwo::seams_for_testing(*rig.driver).initiator.set([&](std::string_view where) {
        if (where != "Sync restoring" || renewals.fetch_add(1) != 0) return;
        if (client_write) rig.driver->set_tracking(false);
        rig.driver->move_axis(0, 1.0);
    });
    rig.mount.set_position(12.0, 45.0);
    rig.mount.set_tracking(true);
    rig.connect();
    rig.driver->move_axis(0, 1.0);
    rig.mount.set_tracking(false);  // as a mount that drops Tracking for a jog
    rig.await_poll_resumed();
    rig.advance(250ms);                          // a poll reads it
    rig.mount.override_reply(":SMMC", "e4", 1);  // the mount refuses a Sync while it moves
    int code = 0;
    auto& sync =
        rig.call([&] { code = alpacacore::test::error_code_of([&] { rig.driver->sync_to_coordinates(12.0, 46.0); }); });
    REQUIRE(rig.mount.wait_for_count(":Q", 1, kReal));
    rig.wait_for_blocked_caller(2);  // the Sync, besides the poll loop and the jog's cap body
    for (int n = 0; n < 40 && !ready(sync, 50ms); ++n) rig.clock.advance(200ms);
    REQUIRE(ready(sync, kReal));
    CHECK(code == static_cast<int>(AlpacaError::InvalidOperation));  // superseded by the renewal
    REQUIRE(renewals.load() == 1);
    REQUIRE(rig.mount.jogging());
    rig.mount.set_tracking(false);  // the second jog drops it too
    rig.await_poll_resumed();
    rig.advance(250ms);
    rig.driver->move_axis(0, 0.0);
    CHECK_FALSE(rig.mount.jogging());
    CHECK(rig.mount.tracking() == !client_write);  // the state before the first MoveAxis, or the client's
}

// #3921: the same for MoveAxis at rate 0, on the axis itself and on the other one.
// Falsified by: zwo_telescope_driver.cpp move_axis() saving tracking_state_cached_ while a restore is still to come.
TEST_CASE("ZWO telescope clock - a MoveAxis during the Tracking restore of a MoveAxis stop keeps the saved one (#3921)",
          "[zwo][telescope][unit][clock][moveaxis]") {
    const bool client_write = GENERATE(false, true);
    const int axis = GENERATE(0, 1);
    CAPTURE(client_write, axis);
    std::atomic<int> stops{0};
    Rig rig;
    alpacacore::vendor::zwo::seams_for_testing(*rig.driver).initiator.set([&](std::string_view where) {
        if (where != "MoveAxis restoring" || stops.fetch_add(1) != 0) return;
        if (client_write) rig.driver->set_tracking(false);
        rig.driver->move_axis(axis, 1.0);
    });
    rig.mount.set_tracking(true);
    rig.connect();
    rig.driver->move_axis(0, 1.0);
    rig.mount.set_tracking(false);  // as a mount that drops Tracking for a jog
    rig.await_poll_resumed();
    rig.advance(250ms);  // a poll reads it
    rig.driver->move_axis(0, 0.0);
    REQUIRE(rig.mount.jogging());
    rig.mount.set_tracking(false);  // the second jog drops it too
    rig.await_poll_resumed();
    rig.advance(250ms);
    rig.driver->move_axis(axis, 0.0);
    CHECK_FALSE(rig.mount.jogging());
    CHECK(rig.mount.tracking() == !client_write);  // the state before the first MoveAxis, or the client's
}

// #3921: the saved state can also be Tracking off, and it must not start the mount after the second jog.
TEST_CASE("ZWO telescope clock - a MoveAxis during the restore of Tracking off leaves Tracking off (#3921)",
          "[zwo][telescope][unit][clock][moveaxis]") {
    std::atomic<int> stops{0};
    Rig rig;
    alpacacore::vendor::zwo::seams_for_testing(*rig.driver).initiator.set([&](std::string_view where) {
        if (where == "MoveAxis restoring" && stops.fetch_add(1) == 0) rig.driver->move_axis(0, 1.0);
    });
    rig.mount.set_tracking(false);
    rig.connect();
    rig.driver->move_axis(0, 1.0);
    rig.driver->move_axis(0, 0.0);
    REQUIRE(stops.load() == 1);
    REQUIRE(rig.mount.jogging());
    rig.driver->move_axis(0, 0.0);
    CHECK_FALSE(rig.mount.jogging());
    CHECK_FALSE(rig.mount.tracking());
}

// #3921: the restore of one jog is over once it was sent. The next jog saves the Tracking that the mount has then,
// which the hand controller can have changed.
TEST_CASE("ZWO telescope clock - a MoveAxis after a finished Tracking restore saves the state the mount has (#3921)",
          "[zwo][telescope][unit][clock][moveaxis]") {
    Rig rig;
    rig.mount.set_tracking(true);
    rig.connect();
    rig.driver->move_axis(0, 1.0);
    rig.driver->move_axis(0, 0.0);
    REQUIRE(rig.mount.tracking());
    rig.mount.set_tracking(false);  // from the hand controller
    rig.await_poll_resumed();
    rig.advance(250ms);  // a poll reads it
    REQUIRE_FALSE(rig.driver->get_tracking());
    rig.driver->move_axis(0, 1.0);
    rig.driver->move_axis(0, 0.0);
    CHECK_FALSE(rig.mount.tracking());
}

// The time limit comes due while the client's own stop waits for the wire. The client stopped the axis, so no text of
// the time limit is kept for Slewing, and the saved Tracking state comes back.
// Falsified by: zwo_telescope_driver.cpp move_axis() not cancelling the cap with the cancel of its axis.
TEST_CASE("ZWO telescope clock - a MoveAxis stop that succeeds keeps no time limit text for Slewing (#3905)",
          "[zwo][telescope][unit][clock][moveaxis]") {
    Rig rig;
    rig.mount.set_tracking(true);
    rig.connect();
    rig.driver->move_axis(0, 1.0);
    REQUIRE(rig.mount.jogging());
    rig.mount.set_tracking(false);                  // as a mount that drops Tracking for a jog
    REQUIRE(rig.clock.wait_for_waiters(2, kReal));  // the poll loop and the cap body
    bool fired = false;
    alpacacore::vendor::zwo::seams_for_testing(*rig.driver).initiator.set([&](std::string_view name) {
        if (name != "MoveAxis" || std::exchange(fired, true)) return;
        for (int n = 0; n < 70; ++n) rig.advance(1s);  // past the 60 s limit and a whole stop check
    });
    REQUIRE_NOTHROW(rig.driver->move_axis(0, 0.0));
    alpacacore::vendor::zwo::seams_for_testing(*rig.driver).initiator.set({});
    REQUIRE(fired);
    CHECK_FALSE(rig.mount.jogging());
    rig.await_poll_resumed();  // a poll reads the mount at rest
    bool slewing = true;
    CHECK(alpacacore::test::error_code_of([&] { slewing = rig.driver->get_slewing(); }) == 0);
    CHECK_FALSE(slewing);
    CHECK(rig.mount.tracking());
}

TEST_CASE("ZWO telescope clock - a sync refused twice falls back to :CM after a further 300 ms",
          "[zwo][telescope][unit][clock]") {
    Rig rig;
    rig.connect();
    rig.mount.override_reply(":SMMC", "e4", 2);
    auto& sync = rig.call([&] { rig.driver->sync_to_coordinates(12.0, 46.0); });
    REQUIRE(rig.mount.wait_for_count(":SMMC", 1, kReal));
    rig.wait_for_blocked_caller();
    rig.advance(200ms);
    REQUIRE(rig.mount.wait_for_count(":SMMC", 2, kReal));
    rig.wait_for_blocked_caller();
    rig.advance(299ms);
    CHECK(rig.mount.count(":CM") == 0);
    rig.advance(1ms);
    REQUIRE(ready(sync, kReal));
    sync.get();
    CHECK(rig.mount.count(":CM") == 1);
    CHECK(rig.mount.count(":Q") == 2);  // one stop before each new try
}

TEST_CASE("ZWO last-resort Sync fences an older GOTO and serializes its target writes",
          "[zwo][telescope][unit][clock][sync-fence]") {
    Rig rig;
    rig.mount.set_position(6.0, -15.0);  // a Sync is bounded to 5 degrees (#2408)
    rig.connect();
    rig.mount.reject_goto("e3", 1);  // a refusal since #2408: the GOTO fails with no stop and no retry
    rig.driver->slew_to_coordinates_async(5.5, 20.0);
    REQUIRE(rig.mount.wait_for_count(":MS", 1, kReal));
    rig.mount.override_reply(":SMMC", "e4", 2);
    // The Sync's 200 ms settle sleep is the next clock registration; wait for that one, since a waiter count cannot
    // tell it from a body still leaving a wait (#2051).
    const auto waits = rig.clock.wait_count();
    auto& sync = rig.call([&] { rig.driver->sync_to_coordinates(6.0, -15.0); });
    REQUIRE(rig.mount.wait_for_count(":SMMC", 1, kReal));
    REQUIRE(rig.clock.wait_for_wait_count(waits + 1, kReal));
    rig.advance_until([&] { return rig.mount.count(":SMMC") == 2; }, 200ms, 1200ms);
    REQUIRE(rig.mount.wait_for_count(":SMMC", 2, kReal));
    rig.wait_for_blocked_caller();
    rig.mount.hold_reply(":Sr");
    rig.clock.advance(300ms);  // do not wait for the caller to settle while its wire reply is held
    REQUIRE(rig.mount.wait_until_held(kReal));
    auto& setter = rig.call([&] { rig.driver->set_target_right_ascension(7.0); });
    const bool finished_early = ready(setter);
    CHECK(rig.driver->get_target_right_ascension() == 6.0);
    rig.mount.release();
    REQUIRE(ready(setter, kReal));
    REQUIRE(ready(sync, kReal));
    setter.get();
    sync.get();
    CHECK_FALSE(finished_early);
    CHECK(rig.mount.count(":CM") == 1);
    CHECK(rig.mount.count(":MS") == 1);  // only the rejected attempt, never an old retry
}

TEST_CASE("ZWO a new GOTO during Sync settling keeps its own target across a retry",
          "[zwo][telescope][unit][clock][sync-fence]") {
    // #2408: e3 is a refusal now, so the retry is e7's; the GOTO's site re-sync (its second ":SMGE") is held until
    // the Sync's last-resort ":CM" has gone out.
    alpacacore::test::Latch latch;
    Rig rig;
    std::atomic<int> sites{0};
    alpacacore::vendor::zwo::seams_for_testing(*rig.driver).goto_send.set([&](std::string_view label) {
        if (label == ":SMGE" && ++sites == 2) latch.block();
    });
    rig.mount.set_position(6.0, -15.0);  // a Sync is bounded to 5 degrees (#2408)
    rig.connect();
    rig.mount.override_reply(":SMMC", "e4", 2);
    auto& sync = rig.call([&] { rig.driver->sync_to_coordinates(6.0, -15.0); });
    REQUIRE(rig.mount.wait_for_count(":SMMC", 1, kReal));
    rig.wait_for_blocked_caller();
    rig.advance(200ms);
    REQUIRE(rig.mount.wait_for_count(":SMMC", 2, kReal));
    rig.wait_for_blocked_caller();
    rig.advance(100ms);  // Sync's last-resort deadline is 200 ms away
    rig.mount.reject_goto("e7", 1);
    rig.driver->slew_to_coordinates_async(5.5, 20.0);
    REQUIRE(rig.mount.wait_for_count(":MS", 1, kReal));
    REQUIRE(latch.wait_entered());
    rig.clock.advance(200ms);
    const bool synced = ready(sync, kReal);
    const int gotos = rig.mount.count(":MS");
    latch.release();
    REQUIRE(synced);
    sync.get();
    CHECK(gotos == 1);
    REQUIRE(rig.mount.wait_for_count(":MS", 2, kReal));
    rig.driver->abort_slew();
    std::string ra, dec;
    for (const auto& command : rig.mount.commands()) {
        if (command.starts_with(":Sr")) ra = command;
        if (command.starts_with(":Sd")) dec = command;
        if (command == ":CM") {
            CHECK(ra == ":Sr06:00:00");
            CHECK(dec == ":Sd-15:00:00");
        }
        if (command == ":MS") {
            CHECK(ra == ":Sr05:30:00");
            CHECK(dec == ":Sd+20:00:00");
        }
    }
    CHECK(rig.mount.count(":CM") == 1);
}

TEST_CASE("ZWO an older Sync never aborts a GOTO accepted while it settled",
          "[zwo][telescope][unit][clock][sync-fence]") {
    Rig rig;
    rig.mount.set_position(6.0, -15.0);  // a Sync is bounded to 5 degrees (#2408)
    rig.connect();
    rig.mount.override_reply(":SMMC", "e4", 2);
    auto& sync = rig.call([&] { rig.driver->sync_to_coordinates(6.0, -15.0); });
    REQUIRE(rig.mount.wait_for_count(":SMMC", 1, kReal));
    rig.wait_for_blocked_caller();  // Sync sent its first ":Q" and waits out the 200 ms settle
    rig.driver->slew_to_coordinates_async(5.5, 20.0);
    REQUIRE(rig.mount.wait_for_count(":MS", 1, kReal));
    rig.await_poll_resumed();  // the GOTO is accepted: it owns the motion now
    const int stops_before = rig.mount.count(":Q");
    rig.advance_until([&] { return ready(sync); }, 200ms, 3s);
    REQUIRE(ready(sync, kReal));
    CHECK(rig.mount.count(":Q") == stops_before);  // the older Sync stopped nothing
    CHECK(rig.mount.count(":SMMC") == 1);          // nor retried its sync over the GOTO
    CHECK(rig.mount.count(":CM") == 0);
    CHECK(rig.driver->get_slewing());  // the GOTO still runs
    require_alpaca_error([&] { sync.get(); }, AlpacaError::InvalidOperation);
}

TEST_CASE("ZWO an older Sync sends no last-resort :CM once a newer GOTO is accepted",
          "[zwo][telescope][unit][clock][sync-fence]") {
    Rig rig;
    rig.mount.set_position(6.0, -15.0);  // a Sync is bounded to 5 degrees (#2408)
    rig.connect();
    rig.mount.override_reply(":SMMC", "e4", 2);
    auto& sync = rig.call([&] { rig.driver->sync_to_coordinates(6.0, -15.0); });
    REQUIRE(rig.mount.wait_for_count(":SMMC", 1, kReal));
    rig.wait_for_blocked_caller();
    rig.advance(200ms);
    REQUIRE(rig.mount.wait_for_count(":SMMC", 2, kReal));
    rig.wait_for_blocked_caller();  // Sync sent its last-resort ":Q" and waits out the 300 ms settle
    rig.driver->slew_to_coordinates_async(5.5, 20.0);
    REQUIRE(rig.mount.wait_for_count(":MS", 1, kReal));
    rig.await_poll_resumed();  // the GOTO is accepted: it owns the motion now
    rig.advance(300ms);
    REQUIRE(ready(sync, kReal));
    CHECK(rig.mount.count(":Sr06:00:00") == 0);  // the GOTO's target registers stay its own
    CHECK(rig.mount.count(":CM") == 0);
    CHECK(rig.driver->get_slewing());  // the GOTO still runs
    require_alpaca_error([&] { sync.get(); }, AlpacaError::InvalidOperation);
}

// #2093: a PulseGuide accepted while an older Sync waits out an "e4" reply is a newer motion command, as a GOTO is:
// the Sync sends nothing after the pulse's ":Mg" (no ":Q" that would stop the pulse, no retried sync).
// Falsified by: zwo_telescope_driver.cpp pulse_guide() without the ++slew_error_epoch_ in its queue section.
TEST_CASE("ZWO an older Sync never stops a newer PulseGuide (#2093)", "[zwo][telescope][unit][clock][sync-fence]") {
    const bool last_resort = GENERATE(false, true);  // the pulse lands in the 200 ms settle, or the 300 ms one
    Rig rig;
    rig.mount.set_position(6.0, -15.0);  // a Sync is bounded to 5 degrees (#2408)
    rig.connect();
    rig.mount.override_reply(":SMMC", "e4", 2);
    auto& sync = rig.call([&] { rig.driver->sync_to_coordinates(6.0, -15.0); });
    REQUIRE(rig.mount.wait_for_count(":SMMC", 1, kReal));
    rig.wait_for_blocked_caller();  // Sync sent its first ":Q" and waits out the 200 ms settle
    if (last_resort) {
        rig.advance(200ms);
        REQUIRE(rig.mount.wait_for_count(":SMMC", 2, kReal));
        rig.wait_for_blocked_caller();  // Sync sent its last-resort ":Q" and waits out the 300 ms settle
    }
    rig.driver->pulse_guide(0, 1000);
    REQUIRE(rig.mount.wait_for_count(":Mg", 1, kReal));
    const auto before = rig.mount.commands();
    const auto pulse_at = static_cast<std::size_t>(
        std::find_if(before.begin(), before.end(), [](const std::string& c) { return c.rfind(":Mg", 0) == 0; }) -
        before.begin());
    rig.advance_until([&] { return ready(sync); }, 100ms, 3s);
    REQUIRE(ready(sync, kReal));
    const auto sent = rig.mount.commands();
    for (std::size_t i = pulse_at + 1; i < sent.size(); ++i) {
        INFO("after the pulse: " << sent[i]);
        CHECK(sent[i] != ":Q");
        CHECK(sent[i].rfind(":SMMC", 0) != 0);
        CHECK(sent[i] != ":CM");
        CHECK(sent[i] != ":Sr06:00:00");
    }
    require_alpaca_error([&] { sync.get(); }, AlpacaError::InvalidOperation);
}

// #2093: a PulseGuide held before it queues (after its checks) while a Sync passes its reset and reads its epoch. The
// pulse then queues and moves the epoch, so the Sync, settling after an "e4", sends nothing after the pulse's ":Mg".
// Falsified by: zwo_telescope_driver.cpp moving the epoch bump out of pulse_guide()'s queue section to before the
// "PulseGuideQueue" seam (the Sync reads the moved epoch as its own and stops the pulse).
TEST_CASE("ZWO a Sync whose reset runs before a PulseGuide queues never stops that pulse (#2093)",
          "[zwo][telescope][unit][clock][sync-fence]") {
    Rig rig;
    std::promise<void> entered;
    std::promise<void> go;
    auto go_future = go.get_future().share();
    std::atomic<bool> armed{true};
    alpacacore::vendor::zwo::seams_for_testing(*rig.driver).initiator.set([&](std::string_view name) {
        if (name == "PulseGuideQueue" && armed.exchange(false)) {
            entered.set_value();
            (void)go_future.wait_for(kReal);
        }
    });
    rig.mount.set_position(6.0, -15.0);  // a Sync is bounded to 5 degrees (#2408)
    rig.connect();
    rig.mount.override_reply(":SMMC", "e4", 2);
    auto pulse = std::async(std::launch::async, [&] { rig.driver->pulse_guide(0, 1000); });
    REQUIRE(entered.get_future().wait_for(kReal) == std::future_status::ready);
    auto& sync = rig.call([&] { rig.driver->sync_to_coordinates(6.0, -15.0); });
    REQUIRE(rig.mount.wait_for_count(":SMMC", 1, kReal));
    rig.wait_for_blocked_caller();  // Sync passed its reset, sent its first ":Q" and waits out the 200 ms settle
    go.set_value();
    REQUIRE_NOTHROW(pulse.get());
    REQUIRE(rig.mount.wait_for_count(":Mg", 1, kReal));
    const auto before = rig.mount.commands();
    const auto pulse_at = static_cast<std::size_t>(
        std::find_if(before.begin(), before.end(), [](const std::string& c) { return c.rfind(":Mg", 0) == 0; }) -
        before.begin());
    rig.advance_until([&] { return ready(sync); }, 100ms, 3s);
    REQUIRE(ready(sync, kReal));
    const auto sent = rig.mount.commands();
    for (std::size_t i = pulse_at + 1; i < sent.size(); ++i) {
        INFO("after the pulse: " << sent[i]);
        CHECK(sent[i] != ":Q");
        CHECK(sent[i].rfind(":SMMC", 0) != 0);
        CHECK(sent[i] != ":CM");
    }
    require_alpaca_error([&] { sync.get(); }, AlpacaError::InvalidOperation);
}

// open-astro#1925: an older Sync settling on "e4" must not stop a newer MoveAxis jog, FindHome, Park or Unpark. The
// initiator seam holds each one right after its wire command, where the old code had not yet moved the Sync epoch;
// the Sync's settle timer runs meanwhile, so its ownership check lands in that window. It must throw, with the
// neutral message, and send nothing (":Q", ":SMMC", ":Sr", ":CM") after the newer command.
// Falsified by: zwo_telescope_driver.cpp park() (and find_home(), move_axis(), unpark()): removing the
// bump_motion_epoch() call before the wire command, so the epoch moves only after it and the Sync still stops it.
TEST_CASE("ZWO an older Sync never stops a newer MoveAxis, FindHome, Park or Unpark (#1925)",
          "[zwo][telescope][unit][clock][sync-fence]") {
    const auto initiator_and_command = GENERATE(
        std::pair<std::string, std::string>{"Park", ":hP"}, std::pair<std::string, std::string>{"FindHome", ":hC"},
        std::pair<std::string, std::string>{"MoveAxis", ":Me"}, std::pair<std::string, std::string>{"Unpark", ":Spu"});
    const std::string& label = initiator_and_command.first;
    const std::string& command = initiator_and_command.second;
    CAPTURE(label);
    alpacacore::test::Latch latch;
    Rig rig;
    alpacacore::vendor::zwo::seams_for_testing(*rig.driver).initiator.set([&](std::string_view name) {
        if (name == label + " sent") latch.block();
    });
    rig.mount.set_position(6.0, -15.0);  // a Sync is bounded to 5 degrees (#2408)
    rig.connect();
    rig.mount.override_reply(":SMMC", "e4", 2);
    auto& sync = rig.call([&] { rig.driver->sync_to_coordinates(6.0, -15.0); });
    REQUIRE(rig.mount.wait_for_count(":SMMC", 1, kReal));
    rig.wait_for_blocked_caller();  // Sync sent its first ":Q" and waits out the 200 ms settle

    auto& initiator = rig.call([&] {
        if (label == "Park") rig.driver->park();
        if (label == "FindHome") rig.driver->find_home();
        if (label == "MoveAxis") rig.driver->move_axis(0, 1.0);
        if (label == "Unpark") rig.driver->unpark();
    });
    const bool held = latch.wait_entered();
    const bool command_sent = rig.mount.wait_for_count(command, 1, kReal);
    if (held && command_sent) rig.advance_until([&] { return ready(sync); }, 200ms, 3s);
    latch.release();  // before any REQUIRE can unwind, so the Rig never waits on the latch
    REQUIRE(held);
    REQUIRE(command_sent);
    REQUIRE(ready(sync, kReal));
    REQUIRE(ready(initiator, kReal));
    initiator.get();

    const auto all = rig.mount.commands();
    const auto command_at =
        std::find_if(all.begin(), all.end(), [&](const std::string& c) { return c.starts_with(command); });
    REQUIRE(command_at != all.end());
    const auto from_sync = [](const std::string& c) {
        return c == ":Q" || c.starts_with(":SMMC") || c.starts_with(":Sr") || c == ":CM";
    };
    CHECK(std::none_of(command_at + 1, all.end(), from_sync));
    try {
        sync.get();
        FAIL("an older Sync must not complete over a newer command");
    } catch (const AlpacaException& ex) {
        CHECK(ex.error_code() == AlpacaError::InvalidOperation);
        CHECK(std::string(ex.what()) == "Sync superseded by a newer command");
    }
    if (label == "MoveAxis") rig.driver->move_axis(0, 0.0);
}

// open-astro#1925 item 2: an AbortSlew during the settle starts no motion, so the superseded text must not say it did.
// Falsified by: zwo_telescope_driver.cpp sync_to_pair(): restoring the message "Sync superseded by a newer motion
// command".
TEST_CASE("ZWO an older Sync superseded by AbortSlew says so without claiming motion (#1925)",
          "[zwo][telescope][unit][clock][sync-fence]") {
    Rig rig;
    rig.mount.set_position(6.0, -15.0);  // a Sync is bounded to 5 degrees (#2408)
    rig.connect();
    rig.mount.override_reply(":SMMC", "e4", 2);
    auto& sync = rig.call([&] { rig.driver->sync_to_coordinates(6.0, -15.0); });
    REQUIRE(rig.mount.wait_for_count(":SMMC", 1, kReal));
    rig.wait_for_blocked_caller();
    rig.driver->abort_slew();
    rig.advance_until([&] { return ready(sync); }, 200ms, 3s);
    REQUIRE(ready(sync, kReal));
    CHECK(rig.mount.count(":SMMC") == 1);
    try {
        sync.get();
        FAIL("a Sync superseded by AbortSlew must fail");
    } catch (const AlpacaException& ex) {
        CHECK(ex.error_code() == AlpacaError::InvalidOperation);
        CHECK(std::string(ex.what()) == "Sync superseded by a newer command");
    }
}

TEST_CASE("ZWO SyncToCoordinates sends its own pair, not a target set earlier",
          "[zwo][telescope][unit][clock][sync-fence]") {
    Rig rig;
    rig.mount.set_position(6.0, -15.0);  // a Sync is bounded to 5 degrees (#2408)
    rig.connect();
    rig.driver->set_target_right_ascension(3.0);
    rig.driver->set_target_declination(10.0);
    rig.driver->sync_to_coordinates(6.0, -15.0);
    bool saw_pair = false;
    for (const auto& command : rig.mount.commands()) {
        if (command.starts_with(":SMMC")) {
            CHECK(command.starts_with(":SMMC06:00:00&-15"));
            saw_pair = true;
        }
    }
    CHECK(saw_pair);
}

// #3921: another client's target write between a slew's publish and its start does not redirect that slew.
TEST_CASE("ZWO SlewToCoordinates sends its own pair, not a target written while it starts",
          "[zwo][telescope][unit][clock]") {
    const bool sync = GENERATE(false, true);
    CAPTURE(sync);
    Rig rig;
    rig.connect();
    rig.driver->set_tracking(true);
    alpacacore::vendor::zwo::seams_for_testing(*rig.driver).initiator.set([&](std::string_view where) {
        if (where == "Slew start") rig.driver->set_target_right_ascension(3.0);
    });
    auto& slew = rig.call_on_clock([&] {
        if (sync) {
            rig.driver->slew_to_coordinates(6.0, -15.0);
        } else {
            rig.driver->slew_to_coordinates_async(6.0, -15.0);
        }
    });
    rig.advance_until([&] { return rig.mount.count(":MS") == 1 && slew.wait_for(0ms) == std::future_status::ready; },
                      50ms, 60s);
    REQUIRE(rig.mount.count(":MS") == 1);
    REQUIRE_NOTHROW(slew.get());
    const auto sent = rig.mount.commands();
    const auto ms = std::find_if(sent.begin(), sent.end(), [](const auto& c) { return c.starts_with(":MS"); });
    const auto ra =
        std::find_if(std::make_reverse_iterator(ms), sent.rend(), [](const auto& c) { return c.starts_with(":Sr"); });
    REQUIRE(ra != sent.rend());
    CHECK(ra->starts_with(":Sr06:00:00"));
}

// #3921: tracking is never turned on between a Park's ":Td" and its ":hP" (an AM5 on firmware 1.8.8 ignores ":hP" while
// it tracks, #2097), nor on a mount that has parked. Both callers wait for a guide pulse first, and the Park starts
// during that wait.
TEST_CASE("ZWO telescope clock - Tracking is not turned on under a Park that started meanwhile",
          "[zwo][telescope][unit][clock][park]") {
    const bool jog_stop = GENERATE(true, false);  // the restore after a MoveAxis, or a client's Tracking=true
    const bool parked = GENERATE(false, true);    // the Park is about to send ":hP", or has ended
    CAPTURE(jog_stop, parked);
    alpacacore::test::Latch held;
    std::atomic<bool> hold_second_park{false};
    Rig rig;
    rig.connect();
    const auto poll = rig.poll_thread();
    rig.driver->set_tracking(true);
    rig.advance(250ms);
    if (jog_stop) rig.driver->move_axis(0, 1.0);
    auto& seams = alpacacore::vendor::zwo::seams_for_testing(*rig.driver);
    seams.goto_send.set([&](std::string_view command) {
        if (command == ":hP" && !parked) held.block();
    });
    // A second Park holds the initiator lock and sends nothing, so the caller stays behind it until the mount has
    // parked.
    seams.initiator.set([&](std::string_view where) {
        if (where == "Park" && hold_second_park) held.block();
    });
    rig.driver->pulse_guide(0, 8000);
    // The poll waits for the pulse, so the last sample ages out and turning Tracking on is not a no-op.
    for (int i = 0; i < 12; ++i) rig.advance(250ms);
    const int enables = rig.mount.count(":Te");
    std::promise<std::thread::id> caller;
    auto& enable = rig.call([&] {
        caller.set_value(std::this_thread::get_id());
        if (jog_stop) {
            rig.driver->move_axis(0, 0.0);
        } else {
            rig.driver->set_tracking(true);
        }
    });
    REQUIRE(rig.clock.wait_for_waiter_thread(caller.get_future().get(), kReal));  // in its wait for the pulse
    if (parked) {
        rig.driver->park();
        hold_second_park = true;
    }
    auto& park = rig.call([&] { rig.driver->park(); });
    REQUIRE(held.wait_entered());
    if (parked) {
        // Not rig.advance(): the caller wakes too and then waits for the lock, not on the clock.
        for (int i = 0; i < 40 && !rig.driver->get_at_park(); ++i) {
            rig.clock.advance(250ms);
            REQUIRE(rig.clock.wait_for_thread_settled(poll, kReal));
        }
        REQUIRE(rig.driver->get_at_park());
    } else {
        rig.clock.advance(1500ms);
        static_cast<void>(rig.mount.wait_for_count(":Te", enables + 1, 300ms));  // comes only with the defect
    }
    held.release();
    REQUIRE_NOTHROW(park.get());
    if (jog_stop) {
        CHECK_NOTHROW(enable.get());
    } else {
        require_alpaca_error([&] { enable.get(); },
                             parked ? AlpacaError::InvalidWhileParked : AlpacaError::InvalidOperation);
    }
    CHECK(rig.mount.count(":Te") == enables);
}

// decision 0022 rule 3 (#3693): the first stopped status after ":hC" lands the FindHome, at once or after the move,
// never at the end of the 5 s window. Slewing is true from the command to that status (rule 2).
TEST_CASE("ZWO telescope clock - FindHome lands on the first stopped status, not at the 5 s window (#3693)",
          "[zwo][telescope][unit][clock][hold-window]") {
    const auto duration = GENERATE(0ms, 3000ms);
    CAPTURE(duration);
    Rig rig;
    rig.connect();
    rig.mount.set_slew_duration(duration);
    rig.advance(250ms);
    CHECK_FALSE(rig.driver->get_slewing());
    rig.driver->find_home();
    CHECK(rig.driver->get_slewing());  // before any status: the window
    CHECK_FALSE(rig.driver->get_at_home());
    rig.advance(250ms);  // the first status after ":hC"
    CHECK(rig.driver->get_slewing() == (duration > 0ms));
    CHECK(rig.driver->get_at_home() == (duration == 0ms));
    for (int i = 0; i < 13; ++i) rig.advance(250ms);  // 3.5 s since the command
    CHECK_FALSE(rig.driver->get_slewing());
    CHECK(rig.driver->get_at_home());
}

// decision 0022 rule 2 (#1834): the stop's ":Q" is an abort, so it ends the jog's 2 s window; Slewing then reads the
// mount. Until #1834 this case pinned Slewing true for the rest of the 2 s window after the stop.
// Falsified by: zwo_telescope_driver.cpp move_axis(): removing the slew_hold_.clear() in the stop branch, so Slewing
// stays true for 2 s after the jog stops.

// #4018: the side the mount is on now says nothing about a target, so with no site the member refuses, as SiderealTime
// does. SideOfPier still answers the direction the mount reports.
TEST_CASE("ZWO telescope - DestinationSideOfPier with no site is refused (#4018)", "[zwo][telescope][unit][clock]") {
    Rig rig("AM5N", false);
    rig.mount.override_reply(":GMGE", "e1#");
    const std::string direction = GENERATE(as<std::string>{}, "E#", "W#", "N#", "e1#");
    CAPTURE(direction);
    rig.mount.override_reply(":Gm", direction);
    rig.connect();
    rig.advance(250ms);
    require_alpaca_error([&] { (void)rig.driver->get_site_longitude(); }, AlpacaError::InvalidOperation);
    require_alpaca_error([&] { (void)rig.driver->get_sidereal_time(); }, AlpacaError::InvalidOperation);
    if (direction == "e1#") {
        require_alpaca_error([&] { (void)rig.driver->get_side_of_pier(); }, AlpacaError::DriverException);
    } else {
        CHECK(rig.driver->get_side_of_pier() == (direction == "E#" ? 1 : direction == "W#" ? 0 : -1));
    }
    for (const double ra : {6.0, 18.0}) {
        std::string message;
        CHECK(alpacacore::test::error_code_of([&] { (void)rig.driver->get_destination_side_of_pier(ra, 10.0); },
                                              &message) == AlpacaError::InvalidOperation);
        CHECK(message.find("SiteLongitude") != std::string::npos);
    }
}

TEST_CASE("ZWO telescope - GOTO retries the missing mount site and uses only a successful reply",
          "[zwo][telescope][unit][clock]") {
    Rig rig("AM5N", false);
    rig.mount.override_reply(":GMGE", "e1#");
    rig.connect();
    require_alpaca_error([&] { (void)rig.driver->get_site_latitude(); }, AlpacaError::InvalidOperation);
    const bool recovered = GENERATE(false, true);
    if (recovered) rig.mount.override_reply(":GMGE", "+25*30:00&+061*15:00#");
    const int reads = rig.mount.count(":GMGE");
    const int writes = rig.mount.count(":SMGE");
    rig.driver->slew_to_coordinates_async(6.0, 30.0);
    REQUIRE(rig.mount.wait_for_count(":MS", 1, kReal));
    CHECK(rig.mount.count(":GMGE") == reads + 1);
    CHECK(rig.mount.count(":SMGE") == writes + (recovered ? 1 : 0));
    if (recovered) {
        CHECK(rig.driver->get_site_latitude() == 25.5);
        CHECK(rig.driver->get_site_longitude() == -61.25);
    } else {
        require_alpaca_error([&] { (void)rig.driver->get_site_longitude(); }, AlpacaError::InvalidOperation);
    }
}

TEST_CASE("ZWO telescope clock - a MoveAxis stop ends the jog's 2 s forced window",
          "[zwo][telescope][unit][clock][hold-window]") {
    Rig rig;
    rig.connect();
    rig.advance(250ms);
    rig.driver->move_axis(0, 1.0);
    rig.advance(250ms);
    CHECK(rig.driver->get_slewing());
    rig.driver->move_axis(0, 0.0);
    rig.mount.set_slew_duration(0ms);
    rig.advance(250ms);
    rig.advance(250ms);  // 0.5 s: a poll has read the stopped mount, inside the old 2 s window
    CHECK_FALSE(rig.driver->get_slewing());
    for (int i = 0; i < 8; ++i) rig.advance(250ms);  // 2.5 s
    CHECK_FALSE(rig.driver->get_slewing());
}

TEST_CASE("ZWO telescope clock - moving status cannot restore AtHome before the final pair",
          "[zwo][telescope][unit][clock]") {
    Rig rig;
    rig.connect();
    rig.driver->find_home();
    rig.mount.override_reply(":GU", "HG");  // home flag lags behind the moving flag
    rig.mount.hold_reply(":GR");
    rig.clock.advance(250ms);
    REQUIRE(rig.mount.wait_until_held(kReal));
    CHECK(rig.driver->get_slewing());
    CHECK_FALSE(rig.driver->get_at_home());
    rig.mount.release();
    REQUIRE(rig.clock.wait_for_woken_settled(kReal));
    CHECK_FALSE(rig.driver->get_at_home());
}

TEST_CASE("ZWO telescope clock - an active jog suppresses a stale Home flag after the guard",
          "[zwo][telescope][unit][clock]") {
    const int axis = GENERATE(0, 1);
    Rig rig;
    rig.connect();
    rig.mount.set_slew_duration(0ms);
    rig.driver->find_home();
    for (int i = 0; i < 20; ++i) rig.advance(250ms);
    REQUIRE(rig.driver->get_at_home());
    rig.driver->move_axis(axis, 1.0);
    rig.mount.override_reply(":GU", "NHG");          // stopped/home telemetry lags behind the commanded jog
    for (int i = 0; i < 9; ++i) rig.advance(250ms);  // beyond the 2 s startup guard
    CHECK(rig.driver->get_slewing());
    CHECK_FALSE(rig.driver->get_at_home());
    rig.driver->move_axis(axis, 0.0);
}

// #3693: the stopped ":GU#" alone does not land a FindHome; the RA/Dec pair of the same poll must answer first.
TEST_CASE("ZWO telescope clock - Home completion needs the final pair after the first stopped status (#3693)",
          "[zwo][telescope][unit][clock][hold-window]") {
    Rig rig;
    rig.connect();
    rig.mount.set_slew_duration(0ms);
    rig.driver->find_home();
    rig.mount.hold_reply(":GR");
    rig.clock.advance(250ms);  // the first status after ":hC" reads stopped while the final pair is held
    REQUIRE(rig.mount.wait_until_held(kReal));
    CHECK(rig.driver->get_slewing());
    CHECK_FALSE(rig.driver->get_at_home());
    rig.mount.release();
    REQUIRE(rig.clock.wait_for_woken_settled(kReal));
    CHECK_FALSE(rig.driver->get_slewing());
    CHECK(rig.driver->get_at_home());
}

// #3693: with no hold-window wait, the Park is judged from its first status; until ":Gps#" answers, the stale Home
// flag stays hidden, and an AM5N that never moves is parked after kParkMotionSettle (2 s), not at 5 s.
TEST_CASE("ZWO telescope clock - pending Park suppresses a stale Home flag until it is judged (#3693)",
          "[zwo][telescope][unit][clock][hold-window]") {
    Rig rig;
    rig.connect();
    rig.mount.set_slew_duration(0ms);
    rig.driver->find_home();
    for (int i = 0; i < 20; ++i) rig.advance(250ms);
    REQUIRE(rig.driver->get_at_home());
    rig.mount.override_reply(":GU", "NHG");
    rig.mount.override_reply(":Gps", "1");
    rig.driver->park();
    for (int i = 0; i < 7; ++i) rig.advance(250ms);  // 1.75 s since Park
    rig.mount.hold_reply(":Gps");
    rig.clock.advance(250ms);  // 2 s: stopped mandatory pair accepted, Park evaluation still pending
    REQUIRE(rig.mount.wait_until_held(kReal));
    CHECK(rig.driver->get_slewing());
    CHECK_FALSE(rig.driver->get_at_home());
    CHECK_FALSE(rig.driver->get_at_park());
    rig.mount.release();
    REQUIRE(rig.clock.wait_for_woken_settled(kReal));
    CHECK(rig.driver->get_at_park());
    CHECK_FALSE(rig.driver->get_slewing());
}

// decision 0022 rules 2 and 3 (#3693): Slewing is true from the call's return; the first stopped status after ":MS"
// acceptance lands the GOTO, well inside the 5 s window it no longer waits for.
TEST_CASE("ZWO telescope clock - a GOTO the mount reports stopped lands on that status, not at the 5 s window (#3693)",
          "[zwo][telescope][unit][clock][hold-window]") {
    Rig rig;
    rig.connect();
    rig.mount.set_slew_duration(0ms);  // the mount reports idle at once
    const auto start = rig.clock.now();
    rig.driver->slew_to_coordinates_async(6.0, 30.0);
    CHECK(rig.driver->get_slewing());
    REQUIRE(rig.mount.wait_for_count(":MS", 1, kReal));
    rig.await_poll_resumed();
    rig.advance(250ms);
    CHECK(rig.clock.now() - start < 2s);
    CHECK_FALSE(rig.driver->get_slewing());
    CHECK(std::abs(rig.driver->get_right_ascension() - 6.0) < 1e-6);
}

// decision 0022 rules 2 and 3 (#3329): the mount's stopped status after motion lands the GOTO, not the 5 s window,
// and the landing clears the window, so a PulseGuide right after is not refused. A far miss still fails at landing.
TEST_CASE("ZWO hold window - a GOTO lands on the mount's stopped status before the 5 s window ends (#3329)",
          "[zwo][telescope][unit][clock][hold-window]") {
    const double short_by = GENERATE(0.0, 3600.0);  // on target, or 1 degree short (a far miss)
    CAPTURE(short_by);
    Rig rig;
    rig.connect();
    rig.mount.set_slew_duration(2s);
    rig.mount.set_land_short_by(short_by);
    const auto start = rig.clock.now();
    rig.driver->slew_to_coordinates_async(6.0, 30.0);
    REQUIRE(rig.mount.wait_for_count(":MS", 1, kReal));
    rig.await_poll_resumed();
    rig.advance_until([&] { return rig.clock.now() - start >= 1500ms; }, 50ms, 2s);
    CHECK(rig.driver->get_slewing());
    rig.advance_until([&] { return rig.clock.now() - start >= 3s; }, 50ms, 2s);
    if (short_by == 0.0) {
        CHECK_FALSE(rig.driver->get_slewing());
        REQUIRE_NOTHROW(rig.driver->pulse_guide(0, 500));
        CHECK(rig.mount.wait_for_count(":Mgn", 1, kReal));
    } else {
        bool threw = false;
        try {
            (void)rig.driver->get_slewing();
        } catch (const AlpacaException&) {
            threw = true;
        }
        CHECK(threw);
    }
}

TEST_CASE("ZWO hold window - a Park lands on the mount's status before the 5 s window ends (#3329)",
          "[zwo][telescope][unit][clock][hold-window]") {
    const std::string model = GENERATE("AM5N", "AM5");
    Rig rig(model);
    rig.connect();
    rig.mount.set_slew_duration(2s);
    rig.advance(250ms);
    rig.driver->park();
    for (int i = 0; i < 6; ++i) rig.advance(250ms);  // 1.5 s since the command
    CHECK(rig.driver->get_slewing());
    CHECK_FALSE(rig.driver->get_at_park());
    for (int i = 0; i < 6; ++i) rig.advance(250ms);  // 3 s
    CHECK_FALSE(rig.driver->get_slewing());
    CHECK(rig.driver->get_at_park());
}

TEST_CASE("ZWO hold window - a FindHome lands on the mount's status before the 5 s window ends (#3329)",
          "[zwo][telescope][unit][clock][hold-window]") {
    Rig rig;
    rig.connect();
    rig.mount.set_slew_duration(2s);
    rig.advance(250ms);
    rig.driver->find_home();
    for (int i = 0; i < 6; ++i) rig.advance(250ms);  // 1.5 s since the command
    CHECK(rig.driver->get_slewing());
    CHECK_FALSE(rig.driver->get_at_home());
    for (int i = 0; i < 6; ++i) rig.advance(250ms);  // 3 s
    CHECK_FALSE(rig.driver->get_slewing());
    CHECK(rig.driver->get_at_home());
    REQUIRE_NOTHROW(rig.driver->pulse_guide(0, 500));  // rule 2: the landing cleared the window
    CHECK(rig.mount.wait_for_count(":Mgn", 1, kReal));
}

// decision 0022 rule 3 (#3693): a Park completes on the first ":Gps#" that reports it parked, at once or after the
// move, never at the end of the 5 s window. An AM5 reads 1 until its axes stop, then 2 (#3448).
TEST_CASE("ZWO telescope clock - a Park lands on the first :Gps# that reports it parked, not at the 5 s window (#3693)",
          "[zwo][telescope][unit][clock][hold-window]") {
    const auto duration = GENERATE(0ms, 3000ms);
    const std::string model = GENERATE("AM5N", "AM5");  // explicit :Gps=2 completion holds on every model
    CAPTURE(duration, model);
    Rig rig(model);
    rig.connect();
    rig.mount.set_slew_duration(duration);
    rig.advance(250ms);
    rig.driver->park();
    CHECK(rig.driver->get_slewing());
    rig.advance(250ms);  // the first status after ":hP"
    CHECK(rig.driver->get_at_park() == (duration == 0ms));
    CHECK(rig.driver->get_slewing() == (duration > 0ms));
    for (int i = 0; i < 13; ++i) rig.advance(250ms);  // 3.5 s since the command
    CHECK_FALSE(rig.driver->get_slewing());
    CHECK(rig.driver->get_at_park());
}

// #3693: with no ":Gps#" answer, a still AM5N is inferred parked after kParkMotionSettle (2 s), not at the 5 s window.
TEST_CASE("ZWO telescope clock - inferred Park completion waits 2 s of stillness, not the 5 s window (#3693)",
          "[zwo][telescope][unit][clock][hold-window]") {
    // "e1" is the AM5N's answer to the unsupported query; "" is a mount that never answers it. Park stops tracking
    // first (#2097), so a silent ":Gps#" runs with tracking off (#2103). It goes silent after Park's own status read:
    // with a timeout under the 600 ms owed-reply bound, a ":GU#" inside a silent ":Gps#"'s owed window times out.
    const std::string reply = GENERATE("0", "1", "x", "e1", "");
    Rig rig("AM5N", true, reply.empty() ? kSilentTimeoutMs : 1000);
    rig.connect();
    rig.mount.set_slew_duration(0ms);
    if (!reply.empty()) rig.mount.override_reply(":Gps", reply);  // unavailable completion indication, stationary
    rig.advance(250ms);
    rig.driver->park();
    if (reply.empty()) rig.mount.go_silent(":Gps");
    for (int i = 0; i < 7; ++i) rig.advance(250ms);  // 1.75 s since the command
    CHECK_FALSE(rig.driver->get_at_park());
    CHECK(rig.driver->get_slewing());                // the park command is still active
    for (int i = 0; i < 7; ++i) rig.advance(250ms);  // 3.5 s
    CHECK(rig.driver->get_at_park());
    CHECK_FALSE(rig.driver->get_slewing());
}

// #2103: a ":Gps#" that never answers leaves a reply owed; the owed-reply fence then spends the next ":GU#"'s whole
// timeout. With tracking off its first byte is 'n' (moving), which must not be read as the status.
TEST_CASE("ZWO telescope clock - a silent :Gps with tracking off never reads as slewing (#2103)",
          "[zwo][telescope][unit][clock]") {
    Rig rig("AM5N", true, kSilentTimeoutMs);
    rig.connect();
    rig.driver->set_tracking(false);
    rig.mount.go_silent(":Gps");
    rig.advance(250ms);
    const int gps_before = rig.mount.count(":Gps");
    for (int i = 0; i < 12; ++i) {  // 3 s
        rig.advance(250ms);
        CHECK_FALSE(rig.driver->get_slewing());
        CHECK(rig.driver->get_link_fault().empty());
    }
    CHECK(rig.mount.count(":Gps") >= gps_before + 2);
    const auto sent = rig.mount.commands();
    const auto gps = std::find(sent.begin(), sent.end(), ":Gps");
    REQUIRE(gps != sent.end());
    CHECK(std::find(gps, sent.end(), ":GU") != sent.end());  // a status query followed the silent one
}

// decision 0022 rule 2 (#3693): a Park the mount ignores fails at kParkMotionSettle (2 s), and that failure ends its
// slew window: a PulseGuide right after is not refused as "a slew, park or home is running" for the rest of 5 s.
TEST_CASE("ZWO telescope clock - a Park the mount ignores ends its slew window when it fails (#3693)",
          "[zwo][telescope][unit][clock][park][hold-window]") {
    Rig rig("AM5");
    rig.connect();
    rig.mount.set_slew_duration(0ms);  // ":hP" lands at once: ":GU" never reports motion
    rig.mount.override_reply(":Gps", "0");
    rig.advance(250ms);
    rig.driver->park();
    for (int i = 0; i < 10; ++i) rig.advance(250ms);  // 2.5 s: the Park has failed, inside the old 5 s window
    CHECK_THROWS(rig.driver->get_at_park());          // the failure is kept
    rig.driver->set_tracking(true);
    REQUIRE_NOTHROW(rig.driver->pulse_guide(0, 100));
    CHECK(rig.mount.wait_for_count(":Mgn", 1, kReal));
}

// #2097: an AM5 on firmware 1.8.8 ignores ":hP#": no motion, ":Gps#" stays 0. Only the AM5N infers a park from
// stillness; elsewhere, a Park the mount says it has not done fails, and both completion properties keep the error.
TEST_CASE("ZWO telescope clock - a Park the mount ignores fails instead of inferring park (#2097)",
          "[zwo][telescope][unit][clock][park]") {
    const std::string model = GENERATE("AM3", "AM3N", "AM5", "AM7", "AM9");  // #2204: AM3N and unlisted models too
    const std::string reply = GENERATE("0", "1");                            // not parked, or a stale in-progress
    Rig rig(model);
    rig.connect();
    rig.mount.set_slew_duration(0ms);  // ":hP" lands at once: ":GU" never reports motion
    rig.mount.override_reply(":Gps", reply);
    rig.advance(250ms);
    rig.driver->park();
    for (int i = 0; i < 7; ++i) {  // to 1.75 s: kParkMotionSettle keeps the Park pending
        rig.advance(250ms);
        CHECK_FALSE(rig.driver->get_at_park());
        CHECK(rig.driver->get_slewing());
    }
    const int gps_before = rig.mount.count(":Gps");
    for (int i = 0; i < 3; ++i) rig.advance(250ms);  // 2.5 s: the settle has ended
    CHECK(rig.mount.count(":Gps") > gps_before);     // the poll judged the Park after the settle
    CHECK_FALSE(rig.mount.slewing());                // and the mount never moved
    for (int read = 0; read < 2; ++read) {
        try {
            rig.driver->get_at_park();
            FAIL("AtPark must report the failed Park");
        } catch (const AlpacaException& ex) {
            CHECK(ex.error_code() == AlpacaError::DriverException);
            CHECK(std::string(ex.what()).find("Park failed") != std::string::npos);
        }
        try {
            rig.driver->get_slewing();
            FAIL("Slewing must report the failed Park");
        } catch (const AlpacaException& ex) {
            CHECK(std::string(ex.what()).find("Park failed") != std::string::npos);
        }
        rig.advance(250ms);
    }
    rig.driver->abort_slew();
    CHECK_FALSE(rig.driver->get_at_park());
    rig.advance(250ms);
    CHECK_FALSE(rig.driver->get_slewing());
    // A new Park clears the old failure before it sends ":hP".
    rig.driver->park();
    CHECK(rig.mount.count(":hP") == 2);
    CHECK_FALSE(rig.driver->get_at_park());
    CHECK(rig.driver->get_slewing());
}

// #2097 root cause on the rig: an AM5 on firmware 1.8.8 ignores ":hP#" while tracking is on, and parks after ":Td#".
// Park stops tracking before it sends ":hP#".
TEST_CASE("ZWO telescope clock - Park stops tracking before :hP so a tracking AM5 parks (#2097)",
          "[zwo][telescope][unit][clock][park]") {
    const std::string model = GENERATE("AM5N", "AM5");
    Rig rig(model);
    rig.mount.set_ignore_park_while_tracking(true);
    rig.mount.set_slew_duration(3000ms);
    rig.connect();
    rig.driver->set_tracking(true);
    rig.advance(250ms);
    REQUIRE(rig.driver->get_tracking());
    rig.driver->park();
    const auto sent = rig.mount.commands();
    const auto td = std::find(sent.begin(), sent.end(), ":Td");
    const auto hp = std::find(sent.begin(), sent.end(), ":hP");
    REQUIRE(hp != sent.end());
    CHECK(td < hp);  // tracking stopped before the park command
    rig.advance(250ms);
    CHECK(rig.mount.slewing());                       // the mount moves to park
    for (int i = 0; i < 22; ++i) rig.advance(250ms);  // 5.75 s
    CHECK(rig.driver->get_at_park());
    CHECK_FALSE(rig.driver->get_slewing());
    CHECK_FALSE(rig.driver->get_tracking());
}

// #2097 keeps the stillness inference where nothing else can tell: a mount that does not answer ":Gps#".
TEST_CASE("ZWO telescope clock - an AM5 without a usable :Gps still infers park from stillness",
          "[zwo][telescope][unit][clock][park]") {
    const std::string reply = GENERATE("x", "e1", "");  // "": never answers (#2103), from after Park's status read
    Rig rig("AM5", true, reply.empty() ? kSilentTimeoutMs : 1000);
    rig.connect();
    rig.mount.set_slew_duration(0ms);
    if (!reply.empty()) rig.mount.override_reply(":Gps", reply);
    rig.advance(250ms);
    rig.driver->park();
    if (reply.empty()) rig.mount.go_silent(":Gps");
    for (int i = 0; i < 22; ++i) rig.advance(250ms);  // 5.5 s
    CHECK(rig.driver->get_at_park());
    CHECK_FALSE(rig.driver->get_slewing());
}

// #2097 scopes the failure to a Park that never moved: motion, then a stop with ":Gps#" 0, still infers park.
TEST_CASE("ZWO telescope clock - an AM5 Park that moved and stopped still infers park on :Gps 0",
          "[zwo][telescope][unit][clock][park]") {
    Rig rig("AM5");
    rig.connect();
    rig.mount.set_slew_duration(3000ms);
    rig.mount.override_reply(":Gps", "0");
    rig.advance(250ms);
    rig.driver->park();
    rig.advance(250ms);
    REQUIRE(rig.mount.slewing());                     // the poll sees motion
    for (int i = 0; i < 21; ++i) rig.advance(250ms);  // 5.5 s: stopped since 3 s
    CHECK(rig.driver->get_at_park());
    CHECK_FALSE(rig.driver->get_slewing());
}

// #2178: an AM5 does not move on Unpark, and ConformU reads Slewing 1.8 s after it.
// Falsified by: zwo_telescope_driver.cpp unpark() arming the Slewing window after ":Spu#".
TEST_CASE("ZWO telescope clock - Slewing is false within one poll of an Unpark that starts no motion (#2178)",
          "[zwo][telescope][unit][clock]") {
    Rig rig;
    rig.mount.set_park_state(2);
    rig.connect();
    rig.advance(250ms);
    REQUIRE(rig.driver->get_at_park());
    rig.driver->unpark();
    rig.advance(250ms);
    CHECK_FALSE(rig.driver->get_slewing());
    CHECK_FALSE(rig.driver->get_at_park());
}

// #2178: dropping the window must not hide a mount that really moves during Unpark.
// Falsified by: zwo_telescope_driver.cpp get_slewing() no longer reading the polled ":GU#" moving status.
TEST_CASE("ZWO telescope clock - Slewing is true after Unpark when the mount reports motion (#2178)",
          "[zwo][telescope][unit][clock]") {
    Rig rig;
    rig.mount.set_park_state(2);
    rig.connect();
    rig.advance(250ms);
    REQUIRE(rig.driver->get_at_park());
    rig.driver->unpark();
    rig.mount.override_reply(":Gps", "0");
    rig.mount.override_reply(":GU", "nGM040001895");
    rig.advance(250ms);
    rig.advance(250ms);
    CHECK(rig.driver->get_slewing());
}

// Operation slot, pulse family: the body waits a pulse step as one clock wait that a cancel wakes, not as 100 ms
// chunks. One advance over the whole step therefore ends the step and the body reconciles against the mount.
// Falsified by: run_pulse_task() waiting the pulse in 100 ms clock_.wait_for chunks (pulse_cv_), so one advance
// wakes one chunk and the reconciliation read (":GD") does not follow.
TEST_CASE("ZWO telescope clock - a pulse step is one clock wait, so one advance ends it",
          "[zwo][telescope][unit][clock][operation-slot]") {
    Rig rig;
    rig.connect();
    rig.driver->pulse_guide(0, 1000);
    REQUIRE(rig.mount.wait_for_count(":Mg", 1, kReal));
    const int positions = rig.mount.count(":GD");
    rig.wait_for_blocked_caller();  // the pulse body, besides the poll loop
    rig.advance(1000ms);
    // Real-time bound on a wire event (the reconciliation read), not a driver timer.
    CHECK(rig.mount.wait_for_count(":GD", positions + 1, 500ms));
}

// MoveAxis supersedes both the running North pulse and its queued successor. Stop the jog before
// sending South because a pulse on a jogging axis is refused (#2459).
// Falsified by: end_pulses() leaving the old North pulse queued, or a superseded drain losing the South pulse.
TEST_CASE("ZWO telescope clock - a pulse queued after a MoveAxis superseded the previous pulse is still sent (PIN)",
          "[zwo][telescope][unit][clock][operation-slot][motion-owner]") {
    Rig rig;
    rig.connect();
    rig.driver->pulse_guide(0, 3000);
    REQUIRE(rig.mount.wait_for_count(":Mg", 1, kReal));
    rig.driver->pulse_guide(0, 500);                   // a second North pulse queues behind the first
    rig.driver->move_axis(1, 1.0);                     // mid-step: supersedes the Dec pulse and clears its queue
    CHECK(rig.mount.wait_for_count(":Mn", 1, kReal));  // the jog reached the mount
    rig.driver->move_axis(1, 0.0);
    rig.driver->pulse_guide(1, 500);
    // Virtual time only: the superseded body wakes and the new pulse is drained.
    rig.advance_until([&] { return rig.mount.count(":Mg") >= 2; }, 100ms, 10s);
    CHECK(rig.mount.wait_for_count(":Mg", 2, kReal));
    CHECK(rig.mount.count(":Mgn") == 1);  // the old queued pulse must never run in the new drain
    CHECK(rig.mount.count(":Mgs") == 1);
}

// Round 2 finding 3: the flag that says a pulse drain runs is cleared on disconnect and on connect, so a pulse after
// a reconnect starts a new drain and reaches the mount.
// Falsified by: zwo_telescope_driver.cpp stop_pulse_drain() and the connect reset (reset_session_state_for_connect)
// both keeping drain_active (the two clears removed together), so the pulse after the reconnect waits for a
// drain that no longer runs and no ":Mg" is sent.
TEST_CASE("ZWO telescope clock - a pulse after a reconnect reaches the mount",
          "[zwo][telescope][unit][clock][operation-slot]") {
    Rig rig;
    rig.connect();
    rig.driver->pulse_guide(0, 3000);
    REQUIRE(rig.mount.wait_for_count(":Mg", 1, kReal));
    rig.driver->set_connected(false);  // the teardown runs on: the pulse body is still being stopped
    require_alpaca_error([&] { rig.driver->pulse_guide(2, 500); }, AlpacaError::NotConnected);
    rig.connect();
    const int pulses = rig.mount.count(":Mg");
    rig.driver->pulse_guide(2, 500);
    CHECK(rig.mount.wait_for_count(":Mg", pulses + 1, kReal));
}

// #2095: a redundant Connected=true drops the queued pulses but leaves the running drain in charge, so the next
// PulseGuide queues behind the step in flight instead of sending its ":Mg" over it. IsPulseGuiding covers the
// running pulse and B's wait behind it.
// Falsified by: zwo_telescope_driver.cpp reset_session_state_for_connect() clearing drain_active on the
// redundant path too, so the next pulse starts a new drain that supersedes the running one; or zeroing
// the pulse window and queue_end there while the drain is kept, so IsPulseGuiding reads false while A runs.
TEST_CASE("ZWO telescope clock - a redundant connect never overlaps the running pulse (#2095)",
          "[zwo][telescope][unit][clock][operation-slot]") {
    Rig rig;
    rig.connect();
    rig.driver->pulse_guide(0, 6000);  // A: two 3000 ms steps
    REQUIRE(rig.mount.wait_for_count(":Mg", 1, kReal));
    rig.wait_for_blocked_caller();    // the drain waits out A's first step
    rig.driver->pulse_guide(1, 500);  // C: queued behind A, on the same axis
    auto& redundant = rig.call([&] { rig.driver->set_connected(true); });
    for (int i = 0; i < 200 && redundant.wait_for(10ms) != std::future_status::ready; ++i) rig.advance(10ms);
    REQUIRE(redundant.wait_for(0ms) == std::future_status::ready);
    redundant.get();
    CHECK(rig.driver->get_is_pulse_guiding());               // A still runs
    rig.driver->pulse_guide(1, 1000);                        // B
    CHECK_FALSE(rig.mount.wait_for_count(":Mg", 2, 200ms));  // B waits for A's step
    bool guiding_until_b = true;
    rig.advance_until(
        [&] {
            const bool guiding = rig.driver->get_is_pulse_guiding();
            if (!guiding && rig.mount.count(":Mgs") == 0) guiding_until_b = false;
            return rig.mount.count(":Mg") >= 3;
        },
        100ms, 10s);
    CHECK(guiding_until_b);  // never false before B's ":Mg"

    std::vector<std::string> pulses;
    for (const auto& command : rig.mount.commands()) {
        if (command.rfind(":Mg", 0) == 0) pulses.push_back(command);
    }
    CHECK(pulses == std::vector<std::string>{":Mgn3000", ":Mgn3000", ":Mgs1000"});  // C was dropped, B came last
}

// open-astro#2165: a client write or MoveAxis stop issued while the telemetry poll owns the link (its ":GR" held in
// flight) reaches the wire right after that exchange, not after the rest of the poll cycle (":GD", ":GZ", ...).
// Falsified by: zwo_mount_protocol_wrapper.cpp lock_exchange() taking mutex_ for a background exchange without
// waiting for the client exchanges already waiting, so the poll thread re-locks it first for every remaining query.
TEST_CASE("ZWO telescope clock - a client command waits for at most one poll exchange (#2165)",
          "[zwo][telescope][unit][clock]") {
    const bool stop = GENERATE(false, true);  // a guide-rate write, or a MoveAxis stop
    const std::string expected = stop ? ":Qe" : ":Rg";
    Rig rig;
    rig.connect();
    if (stop) rig.driver->move_axis(0, 1.0);  // a jog to stop
    rig.mount.hold_reply(":GR");
    rig.clock.advance(250ms);  // the poll starts a cycle: ":GU", then its ":GR" is held
    REQUIRE(rig.mount.wait_until_held(kReal));
    const int poll_queries = static_cast<int>(rig.mount.commands().size());
    auto& client = rig.call([&] {
        if (stop) {
            rig.driver->move_axis(0, 0.0);
        } else {
            rig.driver->set_guide_rate_right_ascension(0.002089);  // 0.5x sidereal
        }
    });
    // Real time for the client to reach the I/O lock behind the held exchange (a rendezvous, not a driver timer).
    CHECK_FALSE(ready(client, 200ms));
    rig.mount.release();
    REQUIRE(ready(client, kReal));
    client.get();
    const auto sent = rig.mount.commands();
    REQUIRE(static_cast<int>(sent.size()) > poll_queries);
    INFO("first command after the held :GR: " << sent[static_cast<std::size_t>(poll_queries)]);
    CHECK(sent[static_cast<std::size_t>(poll_queries)].rfind(expected, 0) == 0);
}

// ---- decision 0022 rule 2: arm before the command, give the window back when the command fails (#1834) ----------

namespace {

// The motion initiators that arm the slew window, with the send-hook label of their command.
struct HoldInitiator {
    std::string name;
    std::string label;
};

void run_initiator(TelescopeDriver& driver, const std::string& name) {
    if (name == "MoveAxis") driver.move_axis(0, 1.0);
    if (name == "FindHome") driver.find_home();
    if (name == "Park") driver.park();
}

AlpacaException injected_send_failure() {
    return AlpacaException("injected send failure", AlpacaError::DriverException);
}

std::thread refuse_pulse_thread(std::function<void()>) {
    throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
}

}  // namespace

// The slew window is armed before the command goes out, so a Slewing read while it is written is true.
// Falsified by: zwo_telescope_driver.cpp arm_slew_hold(): removing slew_hold_.arm(clock_.now(), hold), so the window
// is armed only after the command returns and the read during the send is false.
TEST_CASE("ZWO hold window - MoveAxis, FindHome and Park read Slewing true while their command is sent (#1834)",
          "[zwo][telescope][unit][clock][hold-window]") {
    const auto initiator =
        GENERATE(HoldInitiator{"MoveAxis", ":Rv"}, HoldInitiator{"FindHome", ":hC"}, HoldInitiator{"Park", ":hP"});
    CAPTURE(initiator.name);
    Rig rig;
    std::atomic<int> slewing_at_send{-1};
    alpacacore::vendor::zwo::seams_for_testing(*rig.driver).goto_send.set([&](std::string_view name) {
        if (name == initiator.label) slewing_at_send.store(rig.driver->get_slewing() ? 1 : 0);
    });
    rig.connect();
    rig.advance(250ms);
    REQUIRE_FALSE(rig.driver->get_slewing());
    run_initiator(*rig.driver, initiator.name);
    CHECK(slewing_at_send.load() == 1);
}

// A command that fails to send starts no motion, so its slew window goes: Slewing reads false at once, not for the
// 2 s / 5 s hold.
// Falsified by: zwo_telescope_driver.cpp restore_slew_hold(): removing slew_hold_ = arm.before, so the window armed
// before the failed command stays and Slewing reads true.
TEST_CASE("ZWO hold window - a MoveAxis, FindHome or Park whose command fails leaves Slewing false (#1834)",
          "[zwo][telescope][unit][clock][hold-window]") {
    const auto initiator =
        GENERATE(HoldInitiator{"MoveAxis", ":Rv"}, HoldInitiator{"FindHome", ":hC"}, HoldInitiator{"Park", ":hP"});
    CAPTURE(initiator.name);
    Rig rig;
    alpacacore::vendor::zwo::seams_for_testing(*rig.driver).goto_send.set([&](std::string_view name) {
        if (name == initiator.label) throw injected_send_failure();
    });
    rig.connect();
    rig.advance(250ms);
    REQUIRE_THROWS(run_initiator(*rig.driver, initiator.name));
    CHECK_FALSE(rig.driver->get_slewing());
    CHECK(rig.mount.count(initiator.label) == 0);
}

// decision 0022 rule 3 (#3693): a failed MoveAxis, FindHome or Park leaves an accepted GOTO running and gives its
// window back (#3921). Slewing still follows the mount, which lands the 1 s move at about 1 s, not at the end of the
// GOTO's 5 s window.
TEST_CASE("ZWO hold window - a GOTO fenced by a failed MoveAxis, FindHome or Park lands on the mount's status (#3693)",
          "[zwo][telescope][unit][clock][hold-window]") {
    const auto initiator =
        GENERATE(HoldInitiator{"MoveAxis", ":Rv"}, HoldInitiator{"FindHome", ":hC"}, HoldInitiator{"Park", ":hP"});
    CAPTURE(initiator.name);
    Rig rig;
    alpacacore::vendor::zwo::seams_for_testing(*rig.driver).goto_send.set([&](std::string_view name) {
        if (name == initiator.label) throw injected_send_failure();
    });
    rig.connect();
    rig.mount.set_slew_duration(1s);
    const auto start = rig.clock.now();
    rig.driver->slew_to_coordinates_async(6.0, 30.0);
    REQUIRE(rig.mount.wait_for_count(":MS", 1, kReal));
    rig.await_poll_resumed();  // the GOTO body has accepted ":MS" and armed its 5 s window
    REQUIRE(rig.driver->get_slewing());
    REQUIRE_THROWS(run_initiator(*rig.driver, initiator.name));
    CHECK(rig.driver->get_slewing());  // the mount still moves
    rig.advance_until([&] { return rig.clock.now() - start >= 2s; }, 250ms, 3s);
    CHECK_FALSE(rig.driver->get_slewing());  // the mount stopped at 1 s, inside the old 5 s window
}

// decision 0022 rule 2 (#3693): a MoveAxis that fails during a FindHome gives the window back to that search, which
// still runs: Slewing stays true, the poll resumes, and the search lands on the mount's status as if no jog was tried.
// Falsified by: zwo_telescope_driver.cpp move_axis(): removing poll_pause_.store(false) in the catch of the failed
// send, so the poll stays paused and the FindHome never lands.
TEST_CASE("ZWO hold window - a MoveAxis that fails during a FindHome leaves the search to land (#3693)",
          "[zwo][telescope][unit][clock][hold-window]") {
    Rig rig;
    alpacacore::vendor::zwo::seams_for_testing(*rig.driver).goto_send.set([&](std::string_view name) {
        if (name == ":Rv") throw injected_send_failure();
    });
    rig.connect();
    rig.mount.set_slew_duration(3s);
    rig.advance(250ms);
    REQUIRE_FALSE(rig.driver->get_slewing());
    rig.driver->find_home();
    REQUIRE_THROWS(rig.driver->move_axis(0, 1.0));
    CHECK(rig.driver->get_slewing());
    CHECK(rig.mount.count(":Rv") == 0);
    for (int i = 0; i < 14; ++i) rig.advance(250ms);  // 3.5 s since the command
    CHECK_FALSE(rig.driver->get_slewing());
    CHECK(rig.driver->get_at_home());
}

// A rejected ":MS" started no slew, so the GOTO body ends its window when it keeps the failure, as a stopped body
// does: the next poll publishes the mount's own Home flag instead of a forced "moving" frame for 5 s.
// Falsified by: zwo_telescope_driver.cpp run_goto() abandon(): removing slew_hold_.clear(), so the poll forces at_home
// false until the 5 s window ends.
TEST_CASE("ZWO hold window - a rejected GOTO leaves no slew window behind (#1834)",
          "[zwo][telescope][unit][clock][hold-window]") {
    Rig rig;
    rig.connect();
    rig.mount.set_slew_duration(0ms);
    rig.driver->find_home();
    for (int i = 0; i < 24; ++i) rig.advance(250ms);  // 6 s: home landed, its window closed
    REQUIRE(rig.driver->get_at_home());
    rig.mount.reject_goto("2");
    rig.driver->slew_to_coordinates_async(6.0, 30.0);
    REQUIRE(rig.mount.wait_for_count(":MS", 1, kReal));
    rig.await_poll_resumed();  // the body kept the failure and released the poll
    rig.advance(250ms);        // one full poll cycle after the failure, 0.5 s or less into the 5 s hold
    require_alpaca_error([&] { static_cast<void>(rig.driver->get_slewing()); }, AlpacaError::DriverException);
    CHECK(rig.driver->get_at_home());
}

namespace {

// #3907: IsPulseGuiding raises a failed pulse, so what is left of the axis's pulse window shows in the poll, which
// sends no ":GU#" while it is open and reads again at its next 50 ms check.
bool polls_within(Rig& rig, std::chrono::milliseconds span) {
    const int before = rig.mount.count(":GU");
    rig.advance(span);
    return rig.mount.count(":GU") > before;
}

void require_pulse_failure(Rig& rig) {
    require_alpaca_error([&] { static_cast<void>(rig.driver->get_is_pulse_guiding()); }, AlpacaError::DriverException);
}

}  // namespace

// #3907: a failed ":Mg" is not a completed pulse. IsPulseGuiding raises it until the next PulseGuide or a reconnect,
// and RA and Dec include only the steps that went out.
TEST_CASE("ZWO telescope clock - a failed :Mg is raised by IsPulseGuiding and leaves RA and Dec (#3907)",
          "[zwo][telescope][unit][clock]") {
    const int direction = GENERATE(0, 1, 2, 3);
    const int failed_step = GENERATE(0, 1);  // of a 5000 ms pulse: 3000 ms, then 2000 ms
    CAPTURE(direction, failed_step);
    Rig rig;
    std::atomic<int> sends{0};
    alpacacore::vendor::zwo::seams_for_testing(*rig.driver).goto_send.set([&](std::string_view name) {
        if (name == ":Mg" && sends.fetch_add(1) == failed_step) throw injected_send_failure();
    });
    rig.connect();
    rig.advance(250ms);
    const double ra = rig.driver->get_right_ascension();
    const double dec = rig.driver->get_declination();
    const auto [ra_rate, dec_rate] = rig.driver->get_guide_rate();
    const double rate = direction < 2 ? dec_rate : ra_rate;
    rig.driver->pulse_guide(direction, 5000);
    if (failed_step == 1) {
        REQUIRE(rig.mount.wait_for_count(":Mg", 1, kReal));
        rig.wait_for_blocked_caller();
        CHECK(rig.driver->get_is_pulse_guiding());
        rig.advance(3s);
    }
    REQUIRE(rig.clock.wait_for_waiters(2, kReal));  // the poll loop and the drain's hold after its last task
    REQUIRE(sends.load() == failed_step + 1);
    require_pulse_failure(rig);
    const double moved = failed_step * 3.0 * rate * (direction == 1 || direction == 3 ? -1 : 1);
    CHECK(rig.driver->get_declination() == Catch::Approx(dec + (direction < 2 ? moved : 0.0)).margin(1e-6));
    CHECK(rig.driver->get_right_ascension() == Catch::Approx(ra + (direction < 2 ? 0.0 : moved / 15)).margin(1e-7));

    SECTION("a refused PulseGuide keeps it and the next one clears it") {
        for (int i = 0; i < 4; ++i) rig.advance(500ms);
        require_alpaca_error([&] { rig.driver->pulse_guide(7, 100); }, AlpacaError::InvalidValue);
        require_pulse_failure(rig);
        rig.driver->pulse_guide(direction, 100);
        CHECK(rig.driver->get_is_pulse_guiding());
    }
    SECTION("a redundant Connected=true keeps it") {
        rig.driver->set_connected(true);
        require_pulse_failure(rig);
    }
    SECTION("a reconnect clears it") {
        rig.driver->set_connected(false);
        rig.driver->set_connected(true);
        CHECK_FALSE(rig.driver->get_is_pulse_guiding());
    }
}

// #3907: a ":Mg" that fails after AbortSlew ended its pulse is no failure the client has to see.
TEST_CASE("ZWO telescope clock - a :Mg that fails after AbortSlew ended the pulse keeps no error (#3907)",
          "[zwo][telescope][unit][clock]") {
    Rig rig;
    alpacacore::test::Latch sending;
    alpacacore::vendor::zwo::seams_for_testing(*rig.driver).goto_send.set([&](std::string_view name) {
        if (name != ":Mg") return;
        sending.block();
        throw injected_send_failure();
    });
    rig.connect();
    rig.driver->pulse_guide(0, 3000);
    REQUIRE(sending.wait_entered(kReal));
    // AbortSlew ends the pulse, then waits for the send in flight.
    auto& abort = rig.call([&] { rig.driver->abort_slew(); });
    REQUIRE(alpacacore::test::wait_until([&] { return !rig.driver->get_is_pulse_guiding(); }, kReal));
    sending.release();
    REQUIRE(ready(abort, kReal));
    REQUIRE_NOTHROW(abort.get());
    CHECK_FALSE(rig.driver->get_is_pulse_guiding());
}

namespace {

// A write that is refused while the driver has a record of a motion.
int site_write_code(TelescopeDriver& driver) {
    return alpacacore::test::error_code_of([&] { driver.set_site_elevation(43.0); });
}

int slewing_code(const TelescopeDriver& driver) {
    return alpacacore::test::error_code_of([&] { static_cast<void>(driver.get_slewing()); });
}

}  // namespace

// #4051: the client stopped the FindHome, so the place where the mount stops is no failure.
TEST_CASE("ZWO telescope clock - a FindHome that MoveAxis 0 or a Sync stops ends with no error (#4051)",
          "[zwo][telescope][unit][clock][goto-safety]") {
    const std::string stop = GENERATE("MoveAxis 0", "MoveAxis 1", "Sync");
    CAPTURE(stop);
    Rig rig;
    rig.connect();
    rig.mount.set_slew_duration(60s);
    rig.driver->find_home();
    for (int i = 0; i < 4; ++i) rig.advance(250ms);  // still inside the 5 s window
    REQUIRE(rig.driver->get_slewing());
    if (stop == "Sync") {
        rig.mount.override_reply(":SMMC", "e4", 1);
        const double ra = rig.driver->get_right_ascension();
        const double dec = rig.driver->get_declination();
        auto& sync = rig.call_on_clock([&, ra, dec] { rig.driver->sync_to_coordinates(ra, dec); });
        rig.advance_until([&] { return ready(sync, 0ms); }, 50ms, 10s);
        REQUIRE(ready(sync, kReal));
        REQUIRE_NOTHROW(sync.get());
        CHECK(rig.mount.count(":Q") == 1);
    } else {
        rig.driver->move_axis(stop == "MoveAxis 0" ? 0 : 1, 0.0);
    }
    rig.advance(250ms);
    for (int i = 0; i < 20; ++i) {  // past the wait for a late Home flag
        REQUIRE(slewing_code(*rig.driver) == 0);
        REQUIRE_FALSE(rig.driver->get_slewing());
        rig.advance(250ms);
    }
    CHECK_FALSE(rig.driver->get_at_home());
    CHECK(site_write_code(*rig.driver) == 0);

    // The next FindHome is judged again.
    rig.driver->find_home();
    rig.mount.override_reply(":GU", "nNG#");
    for (int i = 0; i < 20; ++i) rig.advance(250ms);
    CHECK(slewing_code(*rig.driver) == AlpacaError::DriverException);
}

// #4051: a stop that the mount did not hear leaves the FindHome running, so its record and its time limit stay.
TEST_CASE("ZWO telescope clock - a FindHome goes on under its time limit when a MoveAxis 0 does not stop it (#4051)",
          "[zwo][telescope][unit][clock][goto-safety]") {
    Rig rig;
    rig.connect();
    rig.mount.hold_running(true);
    rig.driver->find_home();
    rig.advance(1s);
    rig.mount.ignore_stops(1);
    rig.driver->move_axis(0, 0.0);
    rig.advance(250ms);
    CHECK(rig.driver->get_slewing());
    CHECK(site_write_code(*rig.driver) == AlpacaError::InvalidOperation);
    for (int i = 0; i < 16; ++i) rig.advance(20s);
    const std::string error = alpacacore::test::alpaca_error_message(
        [&] { static_cast<void>(rig.driver->get_slewing()); }, AlpacaError::DriverException);
    CHECK(error.find("FindHome did not end within") != std::string::npos);
}

// #4051: a stop that could not be sent changes nothing in the record of the FindHome.
TEST_CASE("ZWO telescope clock - a MoveAxis 0 that cannot be sent leaves a FindHome judged (#4051)",
          "[zwo][telescope][unit][clock][goto-safety]") {
    Rig rig;
    rig.connect();
    rig.mount.set_slew_duration(60s);
    rig.driver->find_home();
    rig.advance(1s);
    {
        const alpacacore::test::FailedZwoSend fail(":Q#");
        REQUIRE_THROWS(rig.driver->move_axis(0, 0.0));
    }
    rig.advance(250ms);
    CHECK(rig.driver->get_slewing());
    CHECK(site_write_code(*rig.driver) == AlpacaError::InvalidOperation);
    rig.mount.override_reply(":GU", "nNG#");
    for (int i = 0; i < 20; ++i) rig.advance(250ms);
    CHECK(slewing_code(*rig.driver) == AlpacaError::DriverException);
}

// #3907: with the raw override on, a raw command that is not a read can stop or replace the FindHome, also when the
// mount gives it no reply (":Q#"). A raw read and a command that was not sent change nothing.
// Falsified by: zwo_telescope_driver.cpp note_raw_command() not setting home_stopped_, or setting it for a read.
TEST_CASE("ZWO telescope clock - a FindHome that a raw command stops ends with no error (#3907)",
          "[zwo][telescope][unit][clock][goto-safety]") {
    const std::string member = GENERATE("CommandBlind", "CommandBool", "CommandString");
    const std::string command = GENERATE(":Q#", ":MS#", ":GR#", "not sent");
    CAPTURE(member, command);
    Rig rig;
    rig.driver->set_allow_raw_motion_commands(true);
    rig.connect();
    rig.mount.set_slew_duration(60s);
    rig.driver->find_home();
    rig.advance(250ms);
    REQUIRE(rig.driver->get_slewing());
    {
        const alpacacore::test::FailedZwoSend fail(command == "not sent" ? ":Q#" : "");
        const std::string raw = command == "not sent" ? ":Q#" : command;
        const int code = alpacacore::test::error_code_of([&] {
            if (member == "CommandBlind") rig.driver->command_blind(raw, true);
            if (member == "CommandBool") static_cast<void>(rig.driver->command_bool(raw, true));
            if (member == "CommandString") static_cast<void>(rig.driver->command_string(raw, true));
        });
        CHECK((code == 0) == (command != "not sent"));
    }
    rig.mount.override_reply(":GU", "nNG#");
    rig.advance(250ms);
    const bool judged = command == ":GR#" || command == "not sent";
    CHECK(rig.driver->get_slewing() == judged);
    for (int i = 0; i < 20; ++i) rig.advance(250ms);  // past the wait for a late Home flag
    CHECK(slewing_code(*rig.driver) == (judged ? AlpacaError::DriverException : 0));
}

// #4051: only a GOTO that the mount took replaces the FindHome.
TEST_CASE("ZWO telescope clock - a refused GOTO leaves the record of a FindHome, an accepted one ends it (#4051)",
          "[zwo][telescope][unit][clock][goto-safety]") {
    const bool refused = GENERATE(true, false);
    CAPTURE(refused);
    Rig rig;
    rig.connect();
    rig.mount.set_slew_duration(60s);
    rig.driver->find_home();
    rig.advance(1s);
    if (refused) rig.mount.reject_goto("e3", 1);
    rig.driver->slew_to_coordinates_async(6.0, 30.0);
    REQUIRE(rig.mount.wait_for_count(":MS", 1, kReal));
    rig.await_poll_resumed();
    CHECK(site_write_code(*rig.driver) == AlpacaError::InvalidOperation);
    CHECK(slewing_code(*rig.driver) == (refused ? AlpacaError::DriverException : 0));
    CHECK(alpacacore::test::error_code_of([&] { rig.driver->pulse_guide(0, 100); }) == AlpacaError::InvalidOperation);
    for (int i = 0; i < 70; ++i) rig.advance(1s);
    CHECK(site_write_code(*rig.driver) == 0);
    CHECK(rig.driver->get_at_home() == refused);
    CHECK(slewing_code(*rig.driver) == (refused ? AlpacaError::DriverException : 0));
}

// #4051: the GOTO still being set up owns the mount: a ":Q" of the FindHome's time limit there would stop nothing of
// use, and its error would stay over the GOTO.
TEST_CASE("ZWO telescope clock - the time limit of a FindHome waits while a GOTO is set up (#4051)",
          "[zwo][telescope][unit][clock][goto-safety]") {
    alpacacore::test::Latch setup;  // before the rig: the GOTO body leaves it before the driver goes
    Rig rig;
    alpacacore::vendor::zwo::seams_for_testing(*rig.driver).goto_send.set([&](std::string_view label) {
        if (label != ":hC") setup.block();
    });
    rig.connect();
    rig.mount.hold_running(true);
    rig.driver->find_home();
    for (int i = 0; i < 14; ++i) rig.advance(20s);  // 280 s of the search's 300 s
    rig.mount.hold_reply(":GU");
    rig.clock.advance(21s);
    REQUIRE(rig.mount.wait_until_held(kReal));  // a poll that began before the GOTO
    rig.driver->slew_to_coordinates_async(6.0, 30.0);
    REQUIRE(setup.wait_entered());
    rig.mount.release();
    REQUIRE(rig.clock.wait_for_woken_settled(kReal));  // that poll has ended, its time limits checked
    CHECK(rig.mount.count(":Q") == 0);
    setup.release();
    REQUIRE(rig.mount.wait_for_count(":MS", 1, kReal));
    rig.await_poll_resumed();
    CHECK(slewing_code(*rig.driver) == 0);
    CHECK(rig.mount.count(":Q") == 0);
}

// #3907: a FindHome whose mount stops with no Home flag did not arrive. The flag may come some polls after the stop,
// so the operation runs on for a short time first.
TEST_CASE("ZWO telescope clock - a FindHome that stops short is raised by Slewing (#3907)",
          "[zwo][telescope][unit][clock][goto-safety]") {
    Rig rig;
    rig.connect();
    rig.mount.set_slew_duration(60s);
    rig.driver->find_home();
    for (int i = 0; i < 24; ++i) rig.advance(250ms);  // past the 5 s window
    CHECK(rig.driver->get_slewing());
    rig.mount.override_reply(":GU", "nNG#");
    const auto slewing_code = [&] {
        return alpacacore::test::error_code_of([&] { static_cast<void>(rig.driver->get_slewing()); });
    };

    SECTION("the mount never reports home") {
        for (int i = 0; i < 4; ++i) {
            rig.advance(250ms);
            REQUIRE(slewing_code() == 0);
            CHECK(rig.driver->get_slewing());
        }
        for (int i = 0; i < 16; ++i) rig.advance(250ms);
        CHECK(slewing_code() == AlpacaError::DriverException);
        CHECK_FALSE(rig.driver->get_at_home());
        CHECK(rig.mount.count(":Q") == 0);  // at rest: no stop
        rig.driver->find_home();
        CHECK(rig.driver->get_slewing());
        rig.mount.override_reply(":GU", "nNHG#");
        rig.advance(250ms);
        CHECK_FALSE(rig.driver->get_slewing());
        CHECK(rig.driver->get_at_home());
    }
    SECTION("a Park of a mount that is parked already clears the failure") {
        for (int i = 0; i < 20; ++i) rig.advance(250ms);
        REQUIRE(slewing_code() == AlpacaError::DriverException);
        rig.mount.override_reply(":Gps", "2#");
        rig.advance(250ms);
        rig.driver->park();
        CHECK(rig.mount.count(":hP") == 0);
        CHECK(slewing_code() == 0);
    }
    SECTION("the mount reports home some polls later") {
        for (int i = 0; i < 4; ++i) rig.advance(250ms);
        rig.mount.override_reply(":GU", "nNHG#");
        for (int i = 0; i < 20; ++i) rig.advance(250ms);
        REQUIRE(slewing_code() == 0);
        CHECK_FALSE(rig.driver->get_slewing());
        CHECK(rig.driver->get_at_home());
    }
    SECTION("the mount moves on after a stopped status") {
        for (int i = 0; i < 8; ++i) rig.advance(250ms);
        rig.mount.override_reply(":GU", "nG#");
        rig.advance(250ms);
        rig.mount.override_reply(":GU", "nNG#");
        for (int i = 0; i < 8; ++i) rig.advance(250ms);
        REQUIRE(slewing_code() == 0);
        CHECK(rig.driver->get_slewing());
    }
}

// A ":Mg" that fails to send starts no pulse; with nothing queued behind it, its window ends at once rather than after
// the pulse plus 500 ms.
// Falsified by: zwo_telescope_driver.cpp fail_pulse(): removing the pulse.hold.arm(...) statement,
// so the window armed for the 3000 ms pulse stays.
TEST_CASE("ZWO hold window - a failed :Mg ends its pulse window at once (#1834)",
          "[zwo][telescope][unit][clock][hold-window]") {
    Rig rig;
    alpacacore::vendor::zwo::seams_for_testing(*rig.driver).goto_send.set([&](std::string_view name) {
        if (name == ":Mg") throw injected_send_failure();
    });
    rig.connect();
    rig.driver->pulse_guide(0, 3000);
    REQUIRE(rig.clock.wait_for_waiters(2, kReal));  // the poll loop and the drain's hold after its last task
    require_pulse_failure(rig);
    CHECK(polls_within(rig, 300ms));  // the next poll, 250 ms after the connect's
    CHECK(rig.mount.count(":Mg") == 0);
}

// One window covers an axis's queue (#2263: each axis has its own): a failed ":Mg" gives up only its own share. The
// pulse queued behind it on that axis still owns the window (true while the drain reconciles, before the queued task
// starts), and the window then ends at that pulse plus 500 ms, with no time counted for the failed 3000 ms pulse.
// Falsified by: zwo_telescope_driver.cpp fail_pulse(): pulse.hold.clear() in place of the
// pulse.hold.arm(...) that covers the queue, so the poll reads the mount while the queued pulse waits.
TEST_CASE("ZWO hold window - a failed :Mg keeps the window for the pulse queued behind it (#1834)",
          "[zwo][telescope][unit][clock][hold-window]") {
    Rig rig;
    std::atomic<int> pulses_seen{0};
    std::promise<void> first_entered;
    std::promise<void> second_queued;
    auto queued = second_queued.get_future().share();
    alpacacore::vendor::zwo::seams_for_testing(*rig.driver).goto_send.set([&, queued](std::string_view name) {
        if (name != ":Mg" || pulses_seen.fetch_add(1) != 0) return;
        first_entered.set_value();
        static_cast<void>(queued.wait_for(kReal));  // bounded, so a failed case never wedges the drain
        throw injected_send_failure();
    });
    rig.connect();
    rig.mount.hold_reply(":GR");  // the drain's reconciliation read after the failed step (the poll is paused)
    rig.driver->pulse_guide(0, 3000);
    REQUIRE(first_entered.get_future().wait_for(kReal) == std::future_status::ready);
    rig.driver->pulse_guide(1, 1000);  // queued on the same axis before the first ":Mg" fails
    second_queued.set_value();
    const bool held = rig.mount.wait_until_held(kReal);
    rig.mount.release();
    REQUIRE(held);
    REQUIRE(rig.mount.wait_for_count(":Mg", 1, kReal));  // the queued pulse is sent
    rig.wait_for_blocked_caller();
    require_pulse_failure(rig);  // of the first pulse, while the queued one runs
    CHECK_FALSE(polls_within(rig, 1499ms));
    CHECK(polls_within(rig, 100ms));  // 1000 ms + 500 ms: the failed pulse counts for nothing
    require_pulse_failure(rig);
    CHECK(rig.mount.count(":Mgn") == 0);
}

// A ":Mg" step that went out keeps its completion hold when a later ":Mg" fails: the second step of the same pulse,
// or the first step of the pulse queued behind it (the pulse before it skipped its own hold because it was queued).
// The window stays open until the sent step's end plus 500 ms, not only until the failure.
// Falsified by: zwo_telescope_driver.cpp fail_pulse(): arming to queue_until alone in place of
// std::max(queue_until, sent_until), so the window ends at the failure.
TEST_CASE("ZWO hold window - a failed :Mg keeps the completion hold of the step sent before it (#1834)",
          "[zwo][telescope][unit][clock][hold-window]") {
    const bool queued = GENERATE(false, true);
    CAPTURE(queued);
    Rig rig;
    std::atomic<int> pulses_seen{0};
    alpacacore::vendor::zwo::seams_for_testing(*rig.driver).goto_send.set([&](std::string_view name) {
        if (name == ":Mg" && pulses_seen.fetch_add(1) == 1) throw injected_send_failure();
    });
    rig.connect();
    // One 5000 ms pulse sends a 3000 ms step, then fails its second; or a 1000 ms pulse is sent and the 1000 ms pulse
    // queued behind it fails its first.
    const auto sent_step = queued ? 1000ms : 3000ms;
    rig.driver->pulse_guide(0, queued ? 1000 : 5000);
    if (queued) rig.driver->pulse_guide(1, 1000);  // the same axis
    // The sent step's end is stamped at virtual time 0; the drain then waits it out, besides the poll loop.
    REQUIRE(rig.mount.wait_for_count(":Mg", 1, kReal));
    rig.wait_for_blocked_caller();
    rig.advance(sent_step);  // the drain wakes and the next ":Mg" fails
    REQUIRE(pulses_seen.load() == 2);
    require_pulse_failure(rig);
    CHECK_FALSE(polls_within(rig, 499ms));
    CHECK(polls_within(rig, 100ms));  // the sent step's end plus 500 ms
    CHECK(rig.mount.count(":Mg") == 1);
}

// A MoveAxis stop with the other axis idle sends ":Q", which stops an accepted GOTO, so it ends the GOTO's 5 s window:
// Slewing reads the idle mount at once, as after AbortSlew.
// Falsified by: zwo_telescope_driver.cpp move_axis(): removing the slew_hold_.clear() in the stop branch, so the
// stopped GOTO's window keeps Slewing true.
TEST_CASE("ZWO hold window - a MoveAxis stop ends an accepted GOTO's window (#1834)",
          "[zwo][telescope][unit][clock][hold-window]") {
    const int axis = GENERATE(0, 1);
    CAPTURE(axis);
    Rig rig;
    rig.connect();
    rig.mount.set_slew_duration(
        10s);  // still slewing when the stop's ":Q" ends the move (#3693: a stopped status lands)
    rig.driver->slew_to_coordinates_async(6.0, 30.0);
    REQUIRE(rig.mount.wait_for_count(":MS", 1, kReal));
    rig.await_poll_resumed();  // the GOTO body has accepted ":MS" and armed its 5 s window
    REQUIRE(rig.driver->get_slewing());
    rig.driver->move_axis(axis, 0.0);
    // Two poll cycles publish a fresh frame from the stopped mount: only an open window would still force it to moving.
    rig.advance(250ms);
    rig.advance(250ms);
    CHECK_FALSE(rig.driver->get_slewing());
}

// A PulseGuide whose drain the slot refuses to start sends nothing, so it gives the pulse window back:
// IsPulseGuiding is false after the refusal, not for the pulse plus 500 ms.
// Falsified by: zwo_telescope_driver.cpp pulse_guide(): removing the pulse.hold = pulse_before restore in the
// refused-start catch, so the window armed for the 1000 ms pulse stays.
TEST_CASE("ZWO hold window - a refused pulse drain start leaves IsPulseGuiding false (#1834)",
          "[zwo][telescope][unit][clock][hold-window]") {
    Rig rig;
    alpacacore::vendor::zwo::seams_for_testing(*rig.driver).pulse_spawn.set(refuse_pulse_thread);
    rig.connect();
    CHECK_THROWS(rig.driver->pulse_guide(0, 1000));
    CHECK_FALSE(rig.driver->get_is_pulse_guiding());
    CHECK(rig.mount.count(":Mg") == 0);
}

// #3907: a PulseGuide whose drain the slot refuses to start sends nothing, so RA and Dec do not include it.
// Falsified by: zwo_telescope_driver.cpp pulse_guide() clearing the queue of a refused start without
// drop_unsent_pulses_locked().
TEST_CASE("ZWO telescope clock - a refused pulse drain start leaves RA and Dec (#3907)",
          "[zwo][telescope][unit][clock]") {
    const int direction = GENERATE(0, 1, 2, 3);
    CAPTURE(direction);
    Rig rig;
    alpacacore::vendor::zwo::seams_for_testing(*rig.driver).pulse_spawn.set(refuse_pulse_thread);
    rig.connect();
    rig.advance(250ms);
    const double ra = rig.driver->get_right_ascension();
    const double dec = rig.driver->get_declination();
    CHECK_THROWS(rig.driver->pulse_guide(direction, 5000));
    CHECK(rig.mount.count(":Mg") == 0);
    CHECK(rig.driver->get_declination() == Catch::Approx(dec).margin(1e-6));
    CHECK(rig.driver->get_right_ascension() == Catch::Approx(ra).margin(1e-7));
}

// #3907: a redundant Connected=true between the queue step and the refused start drops the pulse from the queue
// with its part of the offset, so the refused start gives nothing back a second time.
// Falsified by: zwo_telescope_driver.cpp reset_session_state_for_connect() clearing the queue without
// drop_unsent_pulses_locked().
TEST_CASE("ZWO telescope clock - a refused pulse drain start after a redundant connect leaves RA and Dec (#3907)",
          "[zwo][telescope][unit][clock]") {
    const int direction = GENERATE(0, 1, 2, 3);
    CAPTURE(direction);
    Rig rig;
    alpacacore::vendor::zwo::seams_for_testing(*rig.driver).pulse_spawn.set(refuse_pulse_thread);
    alpacacore::vendor::zwo::seams_for_testing(*rig.driver).initiator.set([&](std::string_view name) {
        if (name != "PulseGuide") return;
        // Another client, on its own thread: the task is queued, the drain not started.
        std::async(std::launch::async, [&] { rig.driver->set_connected(true); }).get();
    });
    rig.connect();
    rig.advance(250ms);
    const double ra = rig.driver->get_right_ascension();
    const double dec = rig.driver->get_declination();
    CHECK_THROWS(rig.driver->pulse_guide(direction, 5000));
    CHECK(rig.mount.count(":Mg") == 0);
    REQUIRE(rig.driver->get_connected());
    CHECK(rig.driver->get_declination() == Catch::Approx(dec).margin(1e-6));
    CHECK(rig.driver->get_right_ascension() == Catch::Approx(ra).margin(1e-7));
}

// #3907: a redundant Connected=true drops the pulses that no drain has taken, so RA and Dec give back their part of
// the offset. The pulse that the mount has got stays in.
// Falsified by: zwo_telescope_driver.cpp drop_unsent_pulses_locked() leaving the RA or the Dec offset alone.
TEST_CASE("ZWO telescope clock - a redundant connect takes the pulses it drops out of RA and Dec (#3907)",
          "[zwo][telescope][unit][clock]") {
    const int direction = GENERATE(0, 1, 2, 3);
    const bool drain_started = GENERATE(true, false);  // else the connect lands before an accepted drain start
    CAPTURE(direction, drain_started);
    Rig rig;
    if (!drain_started) {
        alpacacore::vendor::zwo::seams_for_testing(*rig.driver).initiator.set([&](std::string_view name) {
            if (name != "PulseGuide") return;
            std::async(std::launch::async, [&] { rig.driver->set_connected(true); }).get();
        });
    }
    rig.connect();
    rig.advance(250ms);
    const double ra = rig.driver->get_right_ascension();
    const double dec = rig.driver->get_declination();
    const auto [ra_rate, dec_rate] = rig.driver->get_guide_rate();
    REQUIRE_NOTHROW(rig.driver->pulse_guide(direction, 3000));
    if (drain_started) {
        REQUIRE(rig.mount.wait_for_count(":Mg", 1, kReal));
        rig.wait_for_blocked_caller();
        rig.driver->pulse_guide(direction, 2000);
        rig.driver->pulse_guide(direction, 1000);
        rig.driver->set_connected(true);
    }
    const double seconds = (drain_started ? 3.0 : 0.0) * (direction == 1 || direction == 3 ? -1 : 1);
    const double dec_moved = direction < 2 ? seconds * dec_rate : 0.0;
    const double ra_moved = direction < 2 ? 0.0 : seconds * ra_rate / 15;
    const auto check_position = [&] {
        CHECK(rig.driver->get_declination() == Catch::Approx(dec + dec_moved).margin(1e-6));
        CHECK(rig.driver->get_right_ascension() == Catch::Approx(ra + ra_moved).margin(1e-7));
    };
    check_position();
    for (int i = 0; i < 30; ++i) rig.advance(250ms);  // past the end of every pulse
    check_position();
    CHECK(rig.mount.count(":Mg") == (drain_started ? 1 : 0));
    CHECK_FALSE(rig.driver->get_is_pulse_guiding());
}

namespace {
constexpr double kSiderealDegPerSec = 360.0 / 86164.0905;
}  // namespace

// open-astro#2462: a GuideRate write of 0 is refused with InvalidValue, before any connection check, on either axis;
// the cached rate stays and nothing is sent (a stored 0 made every later PulseGuide a silent no-op).
// Falsified by: zwo_telescope_driver.cpp set_guide_rate() range check guarded by `effective > 0.0 &&` (the old 0
// exemption: a 0 is stored unsent, no exception).
TEST_CASE("ZWO telescope clock - a GuideRate of 0 is refused and leaves the rate (2462)",
          "[zwo][telescope][unit][guide-rate]") {
    const bool ra = GENERATE(false, true);
    const auto write_zero = [&](Rig& rig) {
        if (ra)
            rig.driver->set_guide_rate_right_ascension(0.0);
        else
            rig.driver->set_guide_rate_declination(0.0);
    };
    Rig rig;
    require_alpaca_error([&] { write_zero(rig); }, AlpacaError::InvalidValue);  // disconnected: the value first
    rig.connect();
    const auto before = rig.driver->get_guide_rate();
    REQUIRE(before.ra > 0.0);
    const int sent = rig.mount.count(":Rg");
    require_alpaca_error([&] { write_zero(rig); }, AlpacaError::InvalidValue);
    CHECK(rig.driver->get_guide_rate().ra == before.ra);
    CHECK(rig.driver->get_guide_rate().dec == before.dec);
    CHECK(rig.mount.count(":Rg") == sent);
}

// open-astro#2462: a mount that takes only the x15 encoding gets the scaled resend, and GuideRate reads the rate the
// mount reports after it.
// Falsified by: zwo_mount_protocol_wrapper.cpp set_guide_rate() resending the unscaled rate (`send_rate(scaled / 15.0,
// 1)`) instead of `send_rate(scaled, 1)` (the mount keeps 0.50x and the write fails).
TEST_CASE("ZWO telescope clock - GuideRate after the x15 fallback is the mount's readback (2462)",
          "[zwo][telescope][unit][guide-rate]") {
    Rig rig;
    rig.mount.set_guide_rate_encoding(FakeZwoMount::GuideRateEncoding::ScaledOnly);
    rig.connect();
    const int reads = rig.mount.count(":Ggr");
    REQUIRE_NOTHROW(rig.driver->set_guide_rate_right_ascension(0.80 * kSiderealDegPerSec));
    CHECK(rig.mount.guide_rate() == "12.0");
    CHECK(rig.mount.count(":Ggr") == reads + 2);  // one readback per encoding
    CHECK(rig.driver->get_guide_rate().ra / kSiderealDegPerSec == Catch::Approx(0.80).margin(0.005));
}

// open-astro#2462: a mount that takes neither encoding fails the write with DriverException, and GuideRate reads the
// rate the mount still runs, not the request.
// Falsified by: zwo_mount_protocol_wrapper.cpp set_guide_rate() returning `guide_rate` after the x15 send instead of
// `get_guide_rate()` (the write passes and GuideRate reads the unsent 0.80x).
TEST_CASE("ZWO telescope clock - a GuideRate the mount does not take fails and reads the mount's rate (2462)",
          "[zwo][telescope][unit][guide-rate]") {
    Rig rig;
    rig.mount.set_guide_rate_encoding(FakeZwoMount::GuideRateEncoding::None);
    rig.connect();
    require_alpaca_error([&] { rig.driver->set_guide_rate_declination(0.80 * kSiderealDegPerSec); },
                         AlpacaError::DriverException);
    CHECK(rig.mount.guide_rate() == "0.50");
    CHECK(rig.driver->get_guide_rate().ra / kSiderealDegPerSec == Catch::Approx(0.50).margin(0.005));
    CHECK(rig.driver->get_guide_rate().dec / kSiderealDegPerSec == Catch::Approx(0.50).margin(0.005));
}

TEST_CASE("ZWO telescope - configured optics survive connect and SlewSettleTime reads back in seconds",
          "[zwo][telescope][unit]") {
    Rig rig;
    rig.driver->set_aperture_diameter(0.18);
    rig.driver->set_focal_length(1.26);
    rig.connect();
    CHECK(rig.driver->get_aperture_diameter() == Catch::Approx(0.18));
    CHECK(rig.driver->get_aperture_area() == Catch::Approx(0.025446900494));
    CHECK(rig.driver->get_focal_length() == Catch::Approx(1.26));
    rig.driver->set_slew_settle_time(7);
    CHECK(rig.driver->get_slew_settle_time() == 7);
}

TEST_CASE("ZWO telescope - AlignmentMode refuses a status frame without either mount mode flag",
          "[zwo][telescope][unit]") {
    Rig rig;
    rig.mount.override_reply(":GU", "nN#", 100);
    rig.connect();
    require_alpaca_error([&] { (void)rig.driver->get_alignment_mode(); }, AlpacaError::DriverException);
}

TEST_CASE("ZWO telescope - a failed position read after Sync drops the old coordinates until a fresh poll",
          "[zwo][telescope][unit][clock][sync]") {
    Rig rig;
    rig.mount.set_sync_applies(true);
    rig.connect();
    REQUIRE(rig.driver->get_right_ascension() == Catch::Approx(12.0));
    rig.mount.hold_reply(":SMMC");
    auto& sync = rig.call([&] { rig.driver->sync_to_coordinates(11.75, 44.0); });
    REQUIRE(rig.mount.wait_until_held(kReal));  // the pre-command position read succeeded
    rig.mount.override_reply(":GR", "bad#", 1);
    rig.mount.release();
    REQUIRE(ready(sync, kReal));
    REQUIRE_NOTHROW(sync.get());
    require_alpaca_error([&] { (void)rig.driver->get_right_ascension(); }, AlpacaError::DriverException);
    require_alpaca_error([&] { (void)rig.driver->get_declination(); }, AlpacaError::DriverException);
    const int reads = rig.mount.count(":GD");
    rig.advance_until([&] { return rig.mount.count(":GD") > reads + 1; }, 250ms, 5s);
    CHECK(rig.driver->get_right_ascension() == Catch::Approx(11.75));
    CHECK(rig.driver->get_declination() == Catch::Approx(44.0));
}

TEST_CASE("ZWO telescope - a refused Unpark consults park status and leaves AtPark consistent",
          "[zwo][telescope][unit][clock]") {
    Rig rig;
    rig.mount.set_park_state(2);
    rig.connect();
    REQUIRE(rig.driver->get_at_park());
    rig.mount.override_reply(":Spu", "0#", 1);
    const std::string park_reply = GENERATE("0#", "x#", "e2#", "1#", "2#", "3#");
    CAPTURE(park_reply);
    rig.mount.override_reply(":Gps", park_reply, 1);
    if (park_reply == "0#" || park_reply == "x#" || park_reply == "e2#") {
        REQUIRE_NOTHROW(rig.driver->unpark());
        CHECK_FALSE(rig.driver->get_at_park());
    } else {
        require_alpaca_error([&] { rig.driver->unpark(); }, AlpacaError::InvalidOperation);
        CHECK(rig.driver->get_at_park());
    }
}

// open-astro#2492: Sync takes its offset from a position read after the sync command, not from the poll's sample
// taken before it. On a mount that applies ":SMMC" to its own coordinates, RA/Dec read the sync position after the
// next poll instead of the sync correction counted twice.
// Falsified by: zwo_telescope_driver.cpp sync_to_pair() taking `raw` from cached_equatorial_ when set instead of
// protocol.get_current_equatorial() (RA reads 12.5, Dec 47.0).
TEST_CASE("ZWO telescope clock - Sync ignores a position sampled before the sync (2492)",
          "[zwo][telescope][unit][clock][sync]") {
    Rig rig;
    rig.mount.set_sync_applies(true);
    rig.connect();
    rig.advance(250ms);  // a poll publishes the pre-sync position (12h, +45)
    REQUIRE(rig.driver->get_right_ascension() == Catch::Approx(12.0).margin(1e-3));
    rig.driver->sync_to_coordinates(12.25, 46.0);
    REQUIRE(rig.mount.ra_hours() == Catch::Approx(12.25).margin(1e-3));
    const int polls = rig.mount.count(":GD");
    rig.advance_until([&] { return rig.mount.count(":GD") > polls + 1; }, 250ms, 5s);
    REQUIRE(rig.mount.count(":GD") > polls + 1);
    CHECK(rig.driver->get_right_ascension() == Catch::Approx(12.25).margin(1e-3));
    CHECK(rig.driver->get_declination() == Catch::Approx(46.0).margin(1e-3));
}

// open-astro#2492: a no-op Tracking write is skipped only while the frame's mandatory sample is 2 s old or less; a
// client write never renews that age. The poll is paused by a pulse, so the sample ages while the first write
// publishes its own Tracking value into the frame.
// Falsified by: zwo_telescope_driver.cpp set_tracking() skipping on a stamp that the client's own write renews
// instead of the frame's mandatory age (the repeated Tracking=false sends no ":Td", count stays at 1).
TEST_CASE("ZWO telescope clock - a repeated Tracking write is sent once the mandatory sample is over 2 s old (2492)",
          "[zwo][telescope][unit][clock]") {
    Rig rig;
    rig.connect();
    rig.advance(250ms);  // a fresh mandatory sample, Tracking on
    REQUIRE(rig.driver->get_tracking());
    const int enables = rig.mount.count(":Te");
    rig.driver->set_tracking(true);
    CHECK(rig.mount.count(":Te") == enables);  // equal to the frame, sample fresh: nothing sent

    rig.driver->pulse_guide(0, 3000);  // pauses the poll, so the mandatory sample ages
    REQUIRE(rig.mount.wait_for_count(":Mg", 1, kReal));
    for (int i = 0; i < 22; ++i) rig.advance(100ms);  // 2200 ms; the pulse ends at 3500 ms
    const int disables = rig.mount.count(":Td");
    rig.driver->set_tracking(false);  // a client write: the frame now says off
    CHECK(rig.mount.count(":Td") == disables + 1);
    rig.driver->set_tracking(false);  // equal to the frame, but the sample is over 2 s old
    CHECK(rig.mount.count(":Td") == disables + 2);
}

// open-astro#2492: ensure_not_parked reads the frame's parked flag while the mandatory sample is fresh. Pins; both
// pass on the cache-lifetime code too.
TEST_CASE("ZWO telescope clock - a slew after Unpark is allowed at once and refused while the frame says parked (2492)",
          "[zwo][telescope][unit][clock]") {
    SECTION("unparked") {
        Rig rig;
        rig.mount.set_park_state(2);
        rig.connect();
        rig.advance(250ms);
        REQUIRE(rig.driver->get_at_park());
        rig.driver->unpark();
        CHECK_NOTHROW(rig.driver->slew_to_coordinates_async(6.0, 30.0));
    }
    SECTION("parked") {
        Rig rig;
        rig.mount.set_park_state(2);
        rig.connect();
        rig.advance(250ms);
        REQUIRE(rig.driver->get_at_park());
        require_alpaca_error([&] { rig.driver->slew_to_coordinates_async(6.0, 30.0); },
                             AlpacaError::InvalidWhileParked);
    }
    SECTION("parked while the next status poll is late") {
        Rig rig;
        rig.mount.set_park_state(2);
        rig.connect();
        rig.advance(250ms);
        REQUIRE(rig.driver->get_at_park());
        rig.mount.hold_reply(":GU");
        rig.clock.advance(250ms);
        REQUIRE(rig.mount.wait_until_held(kReal));
        rig.clock.advance(2100ms);
        require_alpaca_error([&] { rig.driver->slew_to_coordinates_async(6.0, 30.0); },
                             AlpacaError::InvalidWhileParked);
        CHECK(rig.mount.count(":MS") == 0);
        rig.mount.release();
    }
}

// ---- #2895: reply, refusal and argument paths of the driver ----------------------------------------------------

TEST_CASE("ZWO telescope - CommandBool reads 1, T and Y as true and an empty or other reply as false",
          "[zwo][telescope][unit]") {
    Rig rig;
    rig.connect();
    rig.mount.override_reply(":GTa", "1#", 1);
    CHECK(rig.driver->command_bool(":GTa", false));
    rig.mount.override_reply(":GTa", "y#", 1);
    CHECK(rig.driver->command_bool(":GTa", false));
    rig.mount.override_reply(":GTa", "0#", 1);
    CHECK_FALSE(rig.driver->command_bool(":GTa", false));
    rig.mount.override_reply(":GTa", "#", 1);
    CHECK_FALSE(rig.driver->command_bool(":GTa", false));
}

TEST_CASE("ZWO telescope - a firmware refusal of coordinate sync is returned without programming a fallback target",
          "[zwo][telescope][unit][clock]") {
    Rig rig;
    rig.connect();
    rig.mount.override_reply(":SMMC", "e7#", 1);
    require_alpaca_error([&] { rig.driver->sync_to_coordinates(12.0, 45.0); }, AlpacaError::InvalidOperation);
    CHECK(rig.mount.count(":SMMC") == 1);
    CHECK(rig.mount.count(":Sr") == 0);
    CHECK(rig.mount.count(":CM") == 0);
}

TEST_CASE("ZWO telescope - AlignmentMode reads AltAz on a mount in alt-az mode", "[zwo][telescope][unit]") {
    Rig rig;
    rig.mount.set_alt_az(true);
    rig.connect();
    CHECK(rig.driver->get_alignment_mode() == alpacacore::AlignmentMode::AltAz);
}

TEST_CASE("ZWO telescope - a negative or non-finite ApertureDiameter or FocalLength is InvalidValue",
          "[zwo][telescope][unit]") {
    Rig rig;
    require_alpaca_error([&] { rig.driver->set_aperture_diameter(-0.1); }, AlpacaError::InvalidValue);
    require_alpaca_error([&] { rig.driver->set_aperture_diameter(std::nan("")); }, AlpacaError::InvalidValue);
    require_alpaca_error([&] { rig.driver->set_focal_length(-1.0); }, AlpacaError::InvalidValue);
    require_alpaca_error([&] { rig.driver->set_focal_length(std::nan("")); }, AlpacaError::InvalidValue);
}

// The write is refused with a mount error, and the status read either shows tracking still off or fails: the
// mount's own error reaches the client.
TEST_CASE("ZWO telescope - a refused Tracking write raises the mount's error", "[zwo][telescope][unit]") {
    const bool status_fails = GENERATE(false, true);
    CAPTURE(status_fails);
    Rig rig;
    rig.mount.set_tracking(false);
    rig.connect();
    rig.mount.override_reply(":Te", "e2#", 1);
    if (status_fails) rig.mount.override_reply(":GU", "e2#", 1);
    std::string message;
    try {
        rig.driver->set_tracking(true);
    } catch (const AlpacaException& ex) {
        message = ex.what();
    }
    CHECK_FALSE(message.empty());
    CHECK_FALSE(rig.mount.tracking());
}

TEST_CASE("ZWO AM - UTCDate checks the UTC year before sending the time", "[zwo][telescope][unit][utcdate][4171]") {
    using namespace std::chrono;
    alpacacore::test::TimeZoneGuard zone("EST5");
    const auto first = sys_days{year{2000} / January / 1};
    const auto end = sys_days{year{2080} / January / 1};
    Rig rig;
    alpacacore::test::check_mount_clock_window(rig, first, end, [&] { return rig.mount.count(":SMTI"); });
}

TEST_CASE("ZWO telescope - a PulseGuide of 0 ms sends no pulse", "[zwo][telescope][unit]") {
    Rig rig;
    rig.connect();
    rig.driver->pulse_guide(0, 0);
    CHECK(rig.mount.count(":Mg") == 0);
    CHECK_FALSE(rig.driver->get_is_pulse_guiding());
}

// #4115: a pulse of 0 ms gets the answer of any other pulse on that axis.
TEST_CASE("ZWO telescope - a PulseGuide of 0 ms is refused only on the axis a MoveAxis moves (#4115)",
          "[zwo][telescope][unit][moveaxis]") {
    const int axis = GENERATE(0, 1);
    CAPTURE(axis);
    Rig rig;
    rig.connect();
    REQUIRE_NOTHROW(rig.driver->move_axis(axis, 1.0));
    std::string text;
    const int first = axis == 0 ? 2 : 0;  // East and West move RA, North and South move Dec
    for (const int direction : {first, first + 1}) {
        CHECK(alpacacore::test::error_code_of([&] { rig.driver->pulse_guide(direction, 0); }, &text) ==
              AlpacaError::InvalidOperation);
        CHECK(text.find("MoveAxis is moving") != std::string::npos);
    }
    CHECK_NOTHROW(rig.driver->pulse_guide(axis == 0 ? 0 : 2, 0));
    REQUIRE_NOTHROW(rig.driver->move_axis(axis, 0.0));
}

// AxisRates comes from get_axis_rate_ranges(); the single-range member stays the base contract's, so read it here.
TEST_CASE("ZWO telescope - the single axis rate range is the MoveAxis maximum on RA and Dec, none on the third axis",
          "[zwo][telescope][unit]") {
    Rig rig;
    const auto primary = rig.driver->get_axis_rate_range(0);
    const auto secondary = rig.driver->get_axis_rate_range(1);
    const auto tertiary = rig.driver->get_axis_rate_range(2);
    CHECK(primary.first == 0.0);
    CHECK(primary.second > 0.0);
    CHECK(secondary == primary);
    CHECK(primary == rig.driver->get_axis_rate_ranges(0).front());
    CHECK(tertiary == std::pair<double, double>{0.0, 0.0});
}

TEST_CASE("ZWO telescope - a west guide pulse crossing zero reports right ascension on the previous hour",
          "[zwo][telescope][unit][clock]") {
    Rig rig;
    rig.mount.set_position(0.0, 45.0);
    rig.connect();
    rig.advance(250ms);
    REQUIRE(rig.driver->get_right_ascension() == 0.0);
    const double expected = 24.0 - rig.driver->get_guide_rate().ra / 15.0;
    REQUIRE(expected < 24.0);
    rig.driver->pulse_guide(3, 1000);
    REQUIRE(rig.mount.wait_for_count(":Mgw", 1, kReal));
    CHECK(rig.driver->get_right_ascension() == Catch::Approx(expected).margin(1e-8));
    rig.wait_for_blocked_caller();
    const int pairs = rig.mount.count(":GR");
    rig.advance(1000ms);
    REQUIRE(rig.mount.wait_for_count(":GR", pairs + 1, kReal));
    rig.advance(500ms);
    CHECK(rig.driver->get_right_ascension() == Catch::Approx(expected).margin(1e-8));
}

// ITelescopeV4, #3921: a pulse that cannot move the mount is an error, after the state checks.
TEST_CASE("ZWO telescope - a zero guide rate read from the mount refuses a pulse", "[zwo][telescope][unit][clock]") {
    Rig rig;
    rig.mount.override_reply(":Ggr", "0");
    rig.connect();
    REQUIRE(rig.driver->get_guide_rate().ra == 0.0);
    const double ra = rig.driver->get_right_ascension();
    std::string reason;
    for (const int direction : {0, 2}) {
        CHECK(alpacacore::test::error_code_of([&] { rig.driver->pulse_guide(direction, 1000); }, &reason) ==
              AlpacaError::InvalidOperation);
        CHECK(reason.find("guide rate above zero") != std::string::npos);
    }
    CHECK_NOTHROW(rig.driver->pulse_guide(2, 0));
    CHECK_FALSE(rig.driver->get_is_pulse_guiding());
    CHECK(rig.driver->get_right_ascension() == ra);
    rig.advance(1500ms);
    CHECK(rig.mount.count(":Mg") == 0);

    rig.driver->set_tracking(false);
    CHECK(alpacacore::test::error_code_of([&] { rig.driver->pulse_guide(2, 1000); }, &reason) ==
          AlpacaError::InvalidOperation);
    CHECK(reason.find("Tracking") != std::string::npos);
    rig.driver->set_tracking(true);

    rig.mount.override_reply(":Ggr", "0.50");
    rig.driver->set_guide_rate({0.5 * 15.041067 / 3600.0, 0.5 * 15.041067 / 3600.0});
    CHECK_NOTHROW(rig.driver->pulse_guide(2, 1000));
    CHECK(rig.mount.wait_for_count(":Mg", 1, kReal));
}

TEST_CASE("ZWO telescope - a repeated time and site refusal reaches the synchronous slew caller",
          "[zwo][telescope][unit][clock]") {
    Rig rig;
    rig.connect();
    rig.mount.reject_goto("e7");
    auto& slew = rig.call_on_clock([&] { rig.driver->slew_to_coordinates(6.0, 30.0); });
    REQUIRE(rig.mount.wait_for_count(":MS", 2, kReal));
    rig.advance_until([&] { return ready(slew, 2ms); }, 200ms, 5s);
    REQUIRE(ready(slew, kReal));
    std::string reason;
    CHECK(alpacacore::test::error_code_of([&] { slew.get(); }, &reason) == AlpacaError::DriverException);
    CHECK(reason.find("e7") != std::string::npos);
    CHECK(rig.mount.count(":MS") == 2);
}

TEST_CASE("ZWO telescope - a synchronous slew whose dispatch stays pending observes its own deadline",
          "[zwo][telescope][unit][clock]") {
    alpacacore::test::Latch latch;
    Rig rig;
    alpacacore::vendor::zwo::seams_for_testing(*rig.driver).goto_send.set([&](std::string_view name) {
        if (name == ":Sr") latch.block();
    });
    rig.connect();
    auto& slew = rig.call([&] { rig.driver->slew_to_coordinates(6.0, 30.0); });
    REQUIRE(latch.wait_entered());
    rig.wait_for_blocked_caller();  // the synchronous 200 ms wait is armed alongside the paused poll
    rig.clock.advance(15min + 5s);
    const bool returned = ready(slew, kReal);
    latch.release();
    REQUIRE(returned);
    std::string reason;
    CHECK(alpacacore::test::error_code_of([&] { slew.get(); }, &reason) == AlpacaError::DriverException);
    CHECK(reason == "Slew operation timed out");
}

TEST_CASE("ZWO telescope - a westward Sync on a mount that keeps raw coordinates carries across zero RA",
          "[zwo][telescope][unit][clock][sync]") {
    Rig rig;
    rig.mount.set_sync_applies(false);
    rig.mount.set_position(0.05, 45.0);
    rig.connect();
    rig.driver->sync_to_coordinates(23.95, 45.0);
    CHECK(rig.mount.ra_hours() == Catch::Approx(0.05).margin(1e-3));
    CHECK(rig.driver->get_right_ascension() == Catch::Approx(23.95).margin(1e-3));
}

TEST_CASE("ZWO telescope - a failed tracking restore after a manual stop warns and leaves the axis stopped",
          "[zwo][telescope][unit][clock]") {
    using alpacacore::logging::LogLevel;
    std::string warning;
    alpacacore::test::CaseLogSink sink(LogLevel::Warn, [&](LogLevel level, std::string_view message) {
        if (level == LogLevel::Warn && message.starts_with("Unable to restore tracking state after MoveAxis stop")) {
            warning = message;
        }
    });
    Rig rig;
    rig.mount.set_tracking(true);
    rig.connect();
    rig.driver->move_axis(0, 1.0);
    rig.mount.set_tracking(false);
    rig.advance(2500ms);  // a mandatory sample now shows tracking off
    rig.mount.override_reply(":Te", "e2#", 1);
    rig.driver->move_axis(0, 0.0);
    CHECK_FALSE(rig.mount.jogging());
    CHECK_FALSE(rig.mount.tracking());
    CHECK(warning.find("e2") != std::string::npos);
}

TEST_CASE("ZWO telescope - the last jogging axis restores tracking learned after its own start",
          "[zwo][telescope][unit][clock]") {
    Rig rig;
    rig.mount.override_reply(":GU", "e2#");
    rig.connect();
    rig.driver->move_axis(0, 1.0);  // no tracking sample was available when RA began
    rig.mount.override_reply(":GU", "", 0);
    rig.driver->set_tracking(true);
    rig.driver->move_axis(1, 1.0);
    rig.driver->move_axis(1, 0.0);
    REQUIRE(rig.mount.jogging_axes() == 1);

    rig.mount.set_tracking(false);
    rig.advance(2500ms);
    REQUIRE_FALSE(rig.driver->get_tracking());
    const int enables = rig.mount.count(":Te");
    rig.driver->move_axis(0, 0.0);
    CHECK(rig.mount.count(":Te") == enables + 1);
    CHECK(rig.mount.tracking());
    CHECK_FALSE(rig.mount.jogging());
}

TEST_CASE("ZWO telescope - a guide read from before the next pulse cannot publish a new declination",
          "[zwo][telescope][unit][clock]") {
    Rig rig;
    rig.mount.set_position(12.0, 45.0);
    rig.connect();
    REQUIRE(rig.driver->get_declination() == Catch::Approx(45.0));
    rig.driver->pulse_guide(2, 250);
    REQUIRE(rig.mount.wait_for_count(":Mg", 1, kReal));
    REQUIRE(rig.clock.wait_for_waiters(2, kReal));
    rig.mount.set_position(12.0, 5.0);
    rig.mount.hold_reply(":GD");
    rig.clock.advance(250ms);
    REQUIRE(rig.mount.wait_until_held(kReal));
    rig.driver->pulse_guide(2, 1000);
    rig.mount.release();
    REQUIRE(rig.mount.wait_for_count(":Mg", 2, kReal));
    CHECK(rig.driver->get_is_pulse_guiding());
    CHECK(rig.driver->get_declination() == Catch::Approx(45.0));
}

// #3832: the fake mount ignores a Sync, so each Sync sets the Dec offset to its target minus the raw Dec of -45. Four
// Syncs, each inside a 30 degree bound of the last, pin the offset at +90 (reported +45).
namespace {
void pin_dec_offset_at_90(Rig& rig) {
    rig.mount.set_position(12.0, -45.0);
    rig.connect();
    rig.driver->set_max_sync_offset_degrees(30.0);
    for (const double dec : {-16.0, 13.0, 42.0}) rig.driver->sync_to_coordinates(12.0, dec);  // offsets 29, 58, 87
    rig.driver->sync_to_coordinates(12.0, 70.0);  // offset 115, bounded to 90
    REQUIRE(rig.driver->get_declination() == Catch::Approx(45.0).margin(1e-9));
}
}  // namespace

// Falsified by: zwo_telescope_driver.cpp pulse_guide() bounding the Dec offset to +/-180 again (the reported Dec moves
// by the pulse's arcseconds).
TEST_CASE("ZWO telescope - a pulse toward the pole keeps a Dec offset pinned at 90 degrees (#3832)",
          "[zwo][telescope][unit][clock]") {
    Rig rig;
    pin_dec_offset_at_90(rig);
    rig.driver->pulse_guide(0, 1000);  // North: about 7.5 arcseconds at the fake's 0.5x guide rate
    REQUIRE(rig.mount.wait_for_count(":Mgn", 1, kReal));
    CHECK(rig.driver->get_declination() == Catch::Approx(45.0).margin(1e-4));
}

// Falsified by: zwo_telescope_driver.cpp the pulse reconciliation setting dec_offset_deg_ to target_dec -
// eq.dec_degrees with no bound (the reported Dec reads 45, not 40).
TEST_CASE("ZWO telescope - a pulse reconciliation bounds the Dec offset at 90 degrees (#3832)",
          "[zwo][telescope][unit][clock]") {
    Rig rig;
    pin_dec_offset_at_90(rig);
    rig.driver->pulse_guide(1, 250);  // South
    REQUIRE(rig.mount.wait_for_count(":Mgs", 1, kReal));
    REQUIRE(rig.clock.wait_for_waiters(2, kReal));  // the poll loop and the drain's step wait
    // The mount lands 5 degrees past the pulse's prediction.
    rig.mount.set_position(12.0, -50.0);
    rig.advance(250ms);
    REQUIRE(alpacacore::test::wait_until([&] { return rig.driver->get_declination() < 44.0; }));
    CHECK(rig.driver->get_declination() == Catch::Approx(40.0).margin(1e-2));
}

// ---- Interleavings CI took only by chance (#3371): each case puts one client call at one point of a driver body ----

// Falsified by: zwo_telescope_driver.cpp refresh_cached_values() without its update_link_state() (a mount silent for
// 30 s gets one more pass of queries).
TEST_CASE("ZWO telescope clock - a poll pass that finds the link lost sends nothing",
          "[zwo][telescope][unit][clock][interleaving]") {
    Rig rig;
    rig.connect();
    const int reads = rig.mount.count(":GU");
    // The pass's second now() is the guide-pause check, between its two link checks.
    rig.driver_clock.arm(rig.poll_thread(), 2, [&] { rig.clock.advance(alpacacore::util::kLinkStalenessBound + 1s); });
    rig.advance(250ms);
    CHECK_FALSE(rig.driver->get_connected());
    CHECK(rig.driver->get_link_fault() == "ZWO mount telemetry stalled for 30 s");
    CHECK(rig.mount.count(":GU") == reads);
}

// Falsified by: zwo_telescope_driver.cpp refresh_cached_values() not reading poll_stop_ (Connected=true waits for a
// whole poll pass before its own refresh).
TEST_CASE("ZWO telescope clock - a redundant Connected=true during a poll pass stops that pass before it sends",
          "[zwo][telescope][unit][clock][interleaving]") {
    std::promise<void> stopping;
    std::atomic<bool> armed{false};
    Rig rig;
    alpacacore::vendor::zwo::seams_for_testing(*rig.driver).stop_verify.set([&](std::string_view where) {
        if (where == "poll_stop" && armed.exchange(false)) stopping.set_value();
    });
    rig.connect();
    const auto before = rig.mount.commands().size();
    rig.driver_clock.arm(rig.poll_thread(), 2, [&] {
        armed.store(true);
        rig.call([&] { rig.driver->set_connected(true); });
        static_cast<void>(stopping.get_future().wait_for(kReal));
    });
    rig.clock.advance(250ms);
    REQUIRE(alpacacore::test::wait_until([&] { return rig.mount.commands().size() > before; }));
    CHECK(rig.mount.commands()[before].rfind(":SMGE", 0) == 0);  // the refresh's site write, not the pass's ":GU"
    REQUIRE(alpacacore::test::wait_until([&] { return !rig.calls.empty() && ready(rig.calls.back()); }));
    CHECK(rig.driver->get_connected());
}

// Falsified by: zwo_telescope_driver.cpp refresh_cached_values() without the telemetry_paused() return after the
// position reads (the guide command waits behind the poll's optional queries).
TEST_CASE("ZWO telescope clock - a PulseGuide right after a poll's position reads ends that poll before its extras",
          "[zwo][telescope][unit][clock][interleaving]") {
    Rig rig;
    rig.connect();
    rig.mount.override_reply(":GU", "e1", 3);
    for (int i = 0; i < 3; ++i) rig.advance(250ms);
    REQUIRE_FALSE(rig.driver->get_link_fault().empty());
    const int extras = rig.mount.count(":GZ");
    // The poll logs the recovery after it published the position and before its optional reads.
    alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Info,
                                       [&](alpacacore::logging::LogLevel, std::string_view message) {
                                           if (message == "Mount communications restored")
                                               rig.driver->pulse_guide(0, 1000);
                                       });
    rig.advance(250ms);
    CHECK(rig.driver->get_is_pulse_guiding());
    CHECK(rig.mount.count(":GZ") == extras);
    REQUIRE(rig.mount.wait_for_count(":Mgn", 1, kReal));
}

// Falsified by: zwo_telescope_driver.cpp refresh_cached_values() without the return before the Park judgement (a
// lost link is logged as a completed Park).
TEST_CASE("ZWO telescope clock - a poll whose link is lost during its last query judges no Park",
          "[zwo][telescope][unit][clock][interleaving]") {
    alpacacore::test::CaseLog log("ZWO");
    Rig rig("AM5N", false);
    rig.mount.override_reply(":GMGE", "e1");  // no site, so the poll's last query is ":Gm"
    rig.mount.override_reply(":Gps", "e1");   // an AM5N: the driver infers the Park's end from stillness
    rig.mount.set_slew_duration(0ns);
    rig.connect();
    rig.driver->park();
    rig.mount.hold_reply(":Gm");
    rig.clock.advance(3s);  // past the 2 s of stillness that end a Park
    REQUIRE(rig.mount.wait_until_held(kReal));
    rig.lose_link();
    REQUIRE_FALSE(rig.driver->get_connected());
    rig.mount.release();
    rig.driver->set_connected(true);  // joins the poll
    CHECK(log.count("inferring park complete") == 0);
}

// Falsified by: zwo_telescope_driver.cpp run_pulse_task() without its first pulse_stopped() return (the log shows a
// pulse that the mount never got).
TEST_CASE("ZWO telescope clock - a guide pulse popped as the link is lost never runs",
          "[zwo][telescope][unit][clock][interleaving]") {
    alpacacore::test::CaseLog log("ZWO");
    Rig rig;
    // The drain's first now() stamps the task it just took.
    alpacacore::vendor::zwo::seams_for_testing(*rig.driver).pulse_spawn.set(rig.spawn_hooked({}, [&] {
        rig.lose_link();
    }));
    rig.connect();
    rig.driver->pulse_guide(0, 100);
    REQUIRE(alpacacore::test::wait_until([&] { return !rig.driver->get_connected(); }));
    rig.destroy_driver();  // joins the drain
    CHECK(log.count("PulseGuide exec") == 0);
    CHECK(rig.mount.count(":Mg") == 0);
}

// Falsified by: zwo_telescope_driver.cpp run_pulse_task() not reading the other axis's hold.active() (RightAscension
// jumps 5 s, or Declination 68 arcsec, when the shorter pulse ends).
TEST_CASE("ZWO telescope clock - a pulse ending while the other axis is still guided counts that guiding once (#2263)",
          "[zwo][telescope][unit][clock][interleaving]") {
    const bool ra_ends_first = GENERATE(false, true);
    CAPTURE(ra_ends_first);
    Rig rig;
    rig.connect();
    rig.driver->pulse_guide(ra_ends_first ? 0 : 2, 9000);  // the longer pulse: North, or East
    const double ra = rig.driver->get_right_ascension();
    const double dec = rig.driver->get_declination();
    rig.driver->pulse_guide(ra_ends_first ? 2 : 0, 1000);
    REQUIRE(rig.mount.wait_for_count(":Mg", 2, kReal));
    REQUIRE(rig.clock.wait_for_waiters(3, kReal));  // the poll and both drains
    rig.mount.set_position(ra, dec);                // the mount has carried out the longer pulse
    const int pairs = rig.mount.count(":GR");
    rig.advance(1000ms);
    REQUIRE(rig.mount.count(":GR") == pairs + 1);  // the shorter pulse's reconciliation
    // One second of the mount's coordinate format; counted twice, the longer pulse adds 4.5 s of RA or 67 arcsec.
    if (ra_ends_first) {
        CHECK(std::abs(rig.driver->get_declination() - dec) < 1.0 / 3600.0);
    } else {
        CHECK(std::abs(rig.driver->get_right_ascension() - ra) < 1.0 / 3600.0);
    }
}

// Falsified by: zwo_telescope_driver.cpp enforce_motion_bounds() without its connected_ return (a Disconnect stops
// the home search with a ":Q").
TEST_CASE("ZWO telescope clock - a motion bound that falls due as a Disconnect lands sends no stop",
          "[zwo][telescope][unit][clock][interleaving]") {
    Rig rig;
    rig.hold_disconnects();
    rig.connect();
    rig.mount.hold_running(true);
    rig.driver->find_home();
    for (int i = 0; i < 14; ++i) rig.advance(20s);  // 280 s of the search's 300 s
    rig.mount.override_reply(":GU", "e1");
    rig.advance(1s);
    rig.advance(1s);
    {
        // The third failed poll logs the fault last, right before it checks the motion bounds.
        alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Error,
                                           [&](alpacacore::logging::LogLevel, std::string_view message) {
                                               if (message.rfind("Mount communications compromised", 0) == 0)
                                                   rig.start_disconnect();
                                           });
        rig.advance(18s);
    }
    REQUIRE_FALSE(rig.driver->get_connected());
    rig.finish_disconnect();
    CHECK(rig.mount.count(":Q") == 0);  // a Disconnect leaves the search running
}

// Falsified by: zwo_telescope_driver.cpp update_link_state() without its second connected_ check (the Disconnect is
// recorded as a lost link, so the next connect stops the FindHome).
TEST_CASE("ZWO telescope clock - a Disconnect racing the poll's link check is not taken for a lost link",
          "[zwo][telescope][unit][clock][interleaving]") {
    std::atomic<bool> raced{false};
    Rig rig;
    rig.hold_disconnects();
    rig.connect();
    rig.driver->find_home();
    const auto poll = rig.poll_thread();
    rig.mount.hold_reply(":GU");
    rig.clock.advance(250ms);
    REQUIRE(rig.mount.wait_until_held(kReal));
    // After the failed read the poll reads the time for its guide pause, then inside the link check, between that
    // check's two Connected reads.
    rig.driver_clock.arm(poll, 2, [&] {
        rig.start_disconnect();
        raced.store(true);
    });
    rig.mount.drop_link(0ms);
    rig.mount.release();
    REQUIRE(alpacacore::test::wait_until([&] { return raced.load(); }));
    rig.finish_disconnect();
    rig.connect();
    CHECK(rig.mount.count(":Q") == 0);  // a Disconnect leaves the FindHome running; only a lost link owes a stop
}

// Falsified by: zwo_telescope_driver.cpp run_stop_verify() read_status without its owns_locked() return (the log
// reports a failed read on a closed link).
TEST_CASE("ZWO telescope clock - a stop check whose link is lost reads nothing more",
          "[zwo][telescope][unit][clock][interleaving]") {
    alpacacore::test::CaseLog log("MotionGuards");
    std::atomic<bool> fired{false};
    Rig rig;
    alpacacore::vendor::zwo::seams_for_testing(*rig.driver).stop_verify.set([&](std::string_view where) {
        if (where == "read_status" && !fired.exchange(true)) rig.lose_link();
    });
    rig.connect();
    rig.driver->abort_slew();
    rig.advance_until([&] { return !rig.driver->get_connected(); }, 250ms, 5s);
    REQUIRE(fired.load());
    REQUIRE_FALSE(rig.driver->get_connected());
    rig.destroy_driver();  // joins the stop check
    CHECK(log.count("stop verify: read failed") == 0);
    CHECK(rig.mount.count(":Q") == 1);
}

// #4169 (decided by the owner on 2026-12-28): the client's last Tracking write is the state the mount has after the jog
// ends, on every path that puts back the Tracking the jog found.
TEST_CASE("ZWO telescope - a Tracking write during a MoveAxis is the state its stop leaves (#4169)",
          "[zwo][telescope][unit][clock][moveaxis]") {
    const int axis = GENERATE(0, 1);
    const bool written = GENERATE(false, true);
    CAPTURE(axis, written);
    Rig rig;
    rig.mount.set_tracking(!written);
    rig.connect();
    REQUIRE(rig.driver->get_tracking() == !written);
    rig.driver->move_axis(axis, 1.0);
    SECTION("the write is sent") {
        rig.driver->set_tracking(written);
        REQUIRE(rig.mount.tracking() == written);
    }
    SECTION("the mount already reads the written state, so nothing is sent") {
        rig.mount.set_tracking(written);
        rig.advance(2500ms);  // a mandatory sample shows it
        REQUIRE(rig.driver->get_tracking() == written);
        const int writes = rig.mount.count(":Te") + rig.mount.count(":Td");
        rig.driver->set_tracking(written);
        REQUIRE(rig.mount.count(":Te") + rig.mount.count(":Td") == writes);
    }
    rig.driver->move_axis(axis, 0.0);
    CHECK_FALSE(rig.mount.jogging());
    CHECK(rig.mount.tracking() == written);
    CHECK(rig.driver->get_tracking() == written);
}

TEST_CASE("ZWO telescope - a Tracking=true written during a MoveAxis is put back when the jog drops it (#4169)",
          "[zwo][telescope][unit][clock][moveaxis]") {
    const bool state_known = GENERATE(false, true);  // false: no Tracking sample when the jog began, so it saved none
    CAPTURE(state_known);
    Rig rig;
    rig.mount.set_tracking(false);
    if (!state_known) rig.mount.override_reply(":GU", "e2#");
    rig.connect();
    rig.driver->move_axis(0, 1.0);
    rig.mount.override_reply(":GU", "", 0);
    rig.driver->set_tracking(true);
    rig.mount.set_tracking(false);  // as a jog can drop it on the mount
    rig.advance(2500ms);
    REQUIRE_FALSE(rig.driver->get_tracking());
    rig.driver->move_axis(0, 0.0);
    CHECK(rig.mount.tracking());
}

TEST_CASE("ZWO telescope - a Tracking write while both axes jog is the state the last stop leaves (#4169)",
          "[zwo][telescope][unit][clock][moveaxis]") {
    const int first = GENERATE(0, 1);
    const int stopped_first = GENERATE(0, 1);
    const bool written = GENERATE(false, true);
    CAPTURE(first, stopped_first, written);
    Rig rig;
    rig.mount.set_tracking(!written);
    rig.connect();
    rig.driver->move_axis(first, 1.0);
    rig.driver->move_axis(1 - first, 1.0);
    rig.driver->set_tracking(written);
    rig.driver->move_axis(stopped_first, 0.0);
    REQUIRE(rig.mount.jogging_axes() == 1);
    CHECK(rig.mount.tracking() == written);
    rig.driver->move_axis(1 - stopped_first, 0.0);
    CHECK_FALSE(rig.mount.jogging());
    CHECK(rig.mount.tracking() == written);
}

TEST_CASE("ZWO telescope - a Disconnect during a MoveAxis leaves the Tracking the client last wrote (#4169)",
          "[zwo][telescope][unit][clock][moveaxis][goto-safety]") {
    const bool written = GENERATE(false, true);
    CAPTURE(written);
    Rig rig;
    rig.mount.set_tracking(!written);
    rig.connect();
    rig.driver->move_axis(0, 1.0);
    rig.driver->set_tracking(written);
    const int enables = rig.mount.count(":Te");
    rig.driver->set_connected(false);
    REQUIRE(rig.mount.wait_for_count(":Q", 3, kReal));  // ":Qe", ":Qw" and ":Q"; a ":Te" follows them
    CHECK(alpacacore::test::wait_until([&] { return !rig.mount.jogging(); }));
    if (written) CHECK(rig.mount.wait_for_count(":Te", enables + 1, kReal));
    rig.connect();  // the mount has read all of the old link by now
    CHECK(rig.mount.count(":Te") == enables + (written ? 1 : 0));
    CHECK(rig.mount.tracking() == written);
}

TEST_CASE("ZWO telescope - a Tracking write between a MoveAxis's command and its return is kept by the stop (#4169)",
          "[zwo][telescope][unit][clock][moveaxis]") {
    Rig rig;
    alpacacore::vendor::zwo::seams_for_testing(*rig.driver).initiator.set([&](std::string_view step) {
        if (step == "MoveAxis sent") rig.driver->set_tracking(false);
    });
    rig.mount.set_tracking(true);
    rig.connect();
    REQUIRE(rig.driver->get_tracking());
    rig.driver->move_axis(0, 1.0);
    REQUIRE_FALSE(rig.mount.tracking());
    rig.driver->move_axis(0, 0.0);
    CHECK_FALSE(rig.mount.tracking());
}

TEST_CASE("ZWO telescope - a Tracking write between a MoveAxis stop and its restore wins (#4169)",
          "[zwo][telescope][unit][clock][moveaxis]") {
    Rig rig;
    alpacacore::test::Latch latch;
    bool written = false;
    SECTION("before the restore starts") {
        written = GENERATE(false, true);
        rig.mount.set_tracking(!written);
        alpacacore::vendor::zwo::seams_for_testing(*rig.driver).initiator.set([&](std::string_view step) {
            if (step == "MoveAxis restoring") latch.block();
        });
        rig.connect();
        rig.driver->move_axis(0, 1.0);
        auto& stop = rig.call([&] { rig.driver->move_axis(0, 0.0); });
        REQUIRE(latch.wait_entered());
        rig.driver->set_tracking(written);
        latch.release();
        REQUIRE(ready(stop, kReal));
    }
    SECTION("while the restore waits for the other axis's guide pulse") {
        rig.mount.set_tracking(true);
        rig.connect();
        rig.driver->move_axis(0, 1.0);
        rig.driver->pulse_guide(0, 5000);  // north, on the axis that does not jog
        REQUIRE(rig.mount.wait_for_count(":Mg", 1, kReal));
        rig.advance(2500ms);  // the guide pauses the poll: the last sample is too old for the restore to be a no-op
        const int enables = rig.mount.count(":Te");
        auto& stop = rig.call_on_clock([&] { rig.driver->move_axis(0, 0.0); });  // returns in the restore's wait
        REQUIRE(rig.mount.count(":Qw") == 1);
        REQUIRE_FALSE(ready(stop));
        rig.driver->set_tracking(false);
        REQUIRE_FALSE(rig.mount.tracking());
        for (int i = 0; i < 20 && !ready(stop, 10ms); ++i) rig.advance(200ms);
        REQUIRE(ready(stop, kReal));
        CHECK(rig.mount.count(":Te") == enables);
    }
    CHECK_FALSE(rig.mount.jogging());
    CAPTURE(written);
    CHECK(rig.mount.tracking() == written);
}

// The ":Q" of a Sync that the mount refused as moving ends the jog too, and puts its Tracking back.
TEST_CASE("ZWO telescope - a Sync that ends a MoveAxis leaves the Tracking the client last wrote (#4169)",
          "[zwo][telescope][unit][clock][moveaxis]") {
    Rig rig;
    rig.mount.set_position(12.0, 45.0);
    bool written = true;
    SECTION("the mount keeps the write") {
        written = GENERATE(false, true);
        rig.mount.set_tracking(!written);
        rig.connect();
        rig.driver->move_axis(0, 1.0);
        rig.driver->set_tracking(written);
    }
    SECTION("the jog drops the Tracking the client turned on") {
        rig.mount.set_tracking(false);
        rig.connect();
        rig.driver->move_axis(0, 1.0);
        rig.driver->set_tracking(true);
        rig.mount.set_tracking(false);
        rig.advance(2500ms);
        REQUIRE_FALSE(rig.driver->get_tracking());
    }
    CAPTURE(written);
    REQUIRE(rig.mount.jogging());
    rig.mount.override_reply(":SMMC", "e4", 1);  // the mount refuses a Sync while it moves
    auto& sync = rig.call_on_clock([&] { rig.driver->sync_to_coordinates(12.0, 46.0); });
    REQUIRE(rig.mount.wait_for_count(":Q", 1, kReal));
    rig.advance_until([&] { return ready(sync, 0ms); }, 200ms, 5s);
    REQUIRE(ready(sync, kReal));
    sync.get();
    CHECK_FALSE(rig.mount.jogging());
    CHECK(rig.mount.tracking() == written);
}

TEST_CASE("ZWO telescope - a refused Tracking write during a MoveAxis leaves the state the jog found (#4169)",
          "[zwo][telescope][unit][clock][moveaxis]") {
    Rig rig;
    rig.mount.set_tracking(true);
    rig.connect();
    rig.driver->move_axis(0, 1.0);
    rig.mount.override_reply(":Td", "e2#", 1);
    REQUIRE_THROWS_AS(rig.driver->set_tracking(false), AlpacaException);
    rig.mount.set_tracking(false);  // as a jog can drop it on the mount
    rig.advance(2500ms);
    REQUIRE_FALSE(rig.driver->get_tracking());
    rig.driver->move_axis(0, 0.0);
    CHECK(rig.mount.tracking());
}

TEST_CASE("ZWO telescope - a refused Tracking write that the mount already reads is kept by the stop (#4169)",
          "[zwo][telescope][unit][clock][moveaxis]") {
    Rig rig;
    rig.mount.set_tracking(true);
    rig.connect();
    rig.driver->move_axis(0, 1.0);
    rig.mount.set_tracking(false);  // as a jog can drop it; no poll has seen it, so the write goes out
    rig.mount.override_reply(":Td", "e2#", 1);
    REQUIRE_NOTHROW(rig.driver->set_tracking(false));
    REQUIRE(rig.mount.count(":Td") == 1);
    rig.driver->move_axis(0, 0.0);
    CHECK_FALSE(rig.mount.tracking());
}

// Falsified by: zwo_telescope_driver.cpp set_utc_date() without its utc_session_ check (the next session starts from
// the lost session's clock).
TEST_CASE("ZWO telescope clock - a UTCDate write answered as the link is lost sets no clock for the next session",
          "[zwo][telescope][unit][clock][interleaving]") {
    alpacacore::test::Latch answered;
    Rig rig;
    const alpacacore::test::ReleaseLatchOnExit release{answered};
    rig.connect();
    {
        // The wrapper traces the reply after it read it, before the driver publishes the write.
        alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Trace,
                                           [&](alpacacore::logging::LogLevel, std::string_view message) {
                                               if (message.rfind("CMD :SMTI", 0) == 0) answered.block();
                                           });
        auto& write = rig.call([&] { rig.driver->set_utc_date(std::chrono::system_clock::now()); });
        REQUIRE(answered.wait_entered());
        rig.lose_link();
        REQUIRE_FALSE(rig.driver->get_connected());
        answered.release();
        REQUIRE(ready(write, kReal));
        CHECK_NOTHROW(write.get());
    }
    CHECK_FALSE(alpacacore::vendor::zwo::utc_anchor_for_testing(*rig.driver).has_value());
}

// Falsified by: zwo_telescope_driver.cpp update_link_state() without its protocol_.cancel_pending_io() (the GOTO
// sends its target on a link already reported lost).
TEST_CASE("ZWO telescope clock - a GOTO setup whose link is lost sends no target",
          "[zwo][telescope][unit][clock][interleaving]") {
    Rig rig;
    alpacacore::vendor::zwo::seams_for_testing(*rig.driver).goto_send.set([&](std::string_view label) {
        if (label == ":Sr") rig.lose_link();
    });
    rig.connect();
    rig.driver->slew_to_coordinates_async(6.0, 20.0);
    REQUIRE(alpacacore::test::wait_until([&] { return !rig.driver->get_connected(); }));
    alpacacore::vendor::zwo::seams_for_testing(*rig.driver).goto_send.set(nullptr);
    rig.connect();  // joins the GOTO body
    CHECK(rig.mount.count(":Sr") == 0);
    CHECK(rig.mount.count(":MS") == 0);
    CHECK_NOTHROW(rig.driver->get_slewing());  // the lost link is not a failed slew
}

// Falsified by: zwo_telescope_driver.cpp send_goto_locked() going on when its owns() check fails (the aborted GOTO
// sends its other setup calls), and synchronize_mount_time_and_site_for_goto() without its goto_claim_ check
// (UTCDate moves to the host clock).
TEST_CASE("ZWO telescope clock - AbortSlew during a GOTO's setup call ends the setup after that call",
          "[zwo][telescope][unit][clock][interleaving]") {
    const std::string held = GENERATE(":SMGE", ":SMTI", ":Sr");
    CAPTURE(held);
    const alpacacore::test::HostClockTrustGuard trusted(true);
    alpacacore::test::Latch sending;
    Rig rig;
    const alpacacore::test::ReleaseLatchOnExit release{sending};
    rig.mount.set_time_reply("01/02/20&03:04:05&+00:00");
    alpacacore::vendor::zwo::seams_for_testing(*rig.driver).goto_send.set([&](std::string_view label) {
        if (label == held) sending.block();
    });
    rig.connect();
    rig.driver->slew_to_coordinates_async(6.0, 20.0);
    REQUIRE(sending.wait_entered());
    const int times = rig.mount.count(":SMTI");
    auto& abort = rig.call([&] { rig.driver->abort_slew(); });
    // AbortSlew takes the GOTO's claim, then waits for the call in flight; the next poll pass ends Slewing. Steps of
    // 1 ms keep virtual time far from the link's silence bound however late the abort's thread runs.
    REQUIRE(alpacacore::test::wait_until([&] {
        rig.clock.advance(1ms);
        return !rig.driver->get_slewing();
    }));
    sending.release();
    REQUIRE(ready(abort, kReal));
    abort.get();
    CHECK(rig.mount.count(":SMTI") == times + (held == ":SMTI" ? 1 : 0));
    CHECK(rig.mount.count(":Sr") == (held == ":Sr" ? 1 : 0));
    CHECK(rig.mount.count(":Sd") == 0);
    CHECK(rig.mount.count(":MS") == 0);
    // The aborted setup published no host time: UTCDate is still the mount's clock.
    if (held != ":Sr") CHECK(rig.driver->get_utc_date() < std::chrono::system_clock::now() - 24h);
}

// Falsified by: zwo_telescope_driver.cpp send_goto_locked() owns() without connected_ (a GOTO goes out after the
// client has disconnected).
TEST_CASE("ZWO telescope clock - a GOTO setup sends nothing once Connected reads false",
          "[zwo][telescope][unit][clock][interleaving]") {
    const std::string next = GENERATE(":SMGE", ":SMTI", ":Sr");  // the setup's next call as the Disconnect lands
    CAPTURE(next);
    const alpacacore::test::HostClockTrustGuard trusted(true);
    Rig rig;
    const auto disconnect = [&] { rig.start_disconnect(); };
    // The setup's first now() stamps the host time it sent, or reads the client's time it is about to send.
    alpacacore::vendor::zwo::seams_for_testing(*rig.driver)
        .goto_spawn.set(next == ":SMGE" ? rig.spawn_hooked(disconnect) : rig.spawn_hooked({}, disconnect));
    rig.hold_disconnects();
    rig.connect();
    if (next == ":SMTI") rig.driver->set_utc_date(std::chrono::system_clock::now());
    const int sites = rig.mount.count(":SMGE");
    const int times = rig.mount.count(":SMTI");
    rig.driver->slew_to_coordinates_async(6.0, 20.0);
    REQUIRE(alpacacore::test::wait_until([&] { return rig.body_returned.load(); }));
    CHECK_FALSE(rig.driver->get_connected());
    rig.finish_disconnect();
    CHECK(rig.mount.count(":SMGE") == sites + (next == ":SMGE" ? 0 : 1));
    CHECK(rig.mount.count(":SMTI") == times + (next == ":Sr" ? 1 : 0));
    CHECK(rig.mount.count(":Sr") == 0);
    CHECK(rig.mount.count(":MS") == 0);
}

// #3371: another client's call finds the link silent after the setup has sent the RA target. The setup still holds its
// claim, but its slot is cancelled: it does not begin the next send.
// Falsified by: zwo_telescope_driver.cpp send_goto_locked() going on when its owns() check fails (the setup begins
// ":Sd" on the lost link).
TEST_CASE("ZWO telescope clock - a GOTO setup whose link is lost between its targets begins no other send (#3371)",
          "[zwo][telescope][unit][clock][interleaving]") {
    const alpacacore::test::HostClockTrustGuard trusted(true);
    alpacacore::test::Latch sent;
    std::mutex begun_mutex;
    std::vector<std::string> begun;
    Rig rig;
    const alpacacore::test::ReleaseLatchOnExit release{sent};
    auto& seams = alpacacore::vendor::zwo::seams_for_testing(*rig.driver);
    seams.goto_spawn.set(rig.spawn_hooked({}));
    seams.goto_send.set([&](std::string_view label) {
        const std::lock_guard<std::mutex> lock(begun_mutex);
        begun.emplace_back(label);
    });
    rig.connect();
    // Holds the setup after the mount answered the RA target.
    alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Trace,
                                       [&](alpacacore::logging::LogLevel, std::string_view message) {
                                           if (message.rfind("CMD :Sr", 0) == 0) sent.block();
                                       });
    rig.driver->slew_to_coordinates_async(6.0, 20.0);
    REQUIRE(sent.wait_entered());
    rig.lose_link();
    CHECK_FALSE(rig.driver->get_connected());
    sent.release();
    REQUIRE(alpacacore::test::wait_until([&] { return rig.body_returned.load(); }));
    const std::lock_guard<std::mutex> lock(begun_mutex);
    REQUIRE_FALSE(begun.empty());
    CHECK(begun.back() == ":Sr");
    CHECK(rig.mount.count(":MS") == 0);
}

// Falsified by: zwo_telescope_driver.cpp send_goto_locked() going on when its owns() check fails (the GOTO slews
// after its AbortSlew).
TEST_CASE("ZWO telescope clock - AbortSlew while a GOTO waits for a client's target write keeps the GOTO's target back",
          "[zwo][telescope][unit][clock][interleaving]") {
    const alpacacore::test::HostClockTrustGuard trusted(true);
    alpacacore::test::Latch synced;
    std::atomic<bool> fenced{false};
    Rig rig;
    const alpacacore::test::ReleaseLatchOnExit release{synced};
    rig.mount.set_time_reply("01/02/20&03:04:05&+00:00");
    alpacacore::vendor::zwo::seams_for_testing(*rig.driver).goto_spawn.set(rig.spawn_hooked({}));
    alpacacore::vendor::zwo::seams_for_testing(*rig.driver).initiator.set([&](std::string_view name) {
        if (name == "AbortSlew") fenced.store(true);  // it has taken the GOTO's claim
    });
    rig.connect();
    {
        // Holds the setup after the mount answered its time write, still on the I/O lock.
        alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Trace,
                                           [&](alpacacore::logging::LogLevel, std::string_view message) {
                                               if (message.rfind("CMD :SMTI", 0) == 0) synced.block();
                                           });
        rig.driver->slew_to_coordinates_async(6.0, 20.0);
        REQUIRE(synced.wait_entered());
        // The client's write takes the target registers, then waits for the I/O lock.
        rig.mount.hold_reply(":Sd");
        auto& target = rig.call([&] { rig.driver->set_target_declination(33.0); });
        REQUIRE(alpacacore::test::wait_until([&] { return rig.driver->get_target_declination() == 33.0; }));
        synced.release();
        REQUIRE(rig.mount.wait_until_held(kReal));
        // UTCDate moves from the mount's clock to the host's: the setup has ended and goes on to its target.
        REQUIRE(alpacacore::test::wait_until(
            [&] { return rig.driver->get_utc_date() > std::chrono::system_clock::now() - 24h; }));
        auto& abort = rig.call([&] { rig.driver->abort_slew(); });
        REQUIRE(alpacacore::test::wait_until([&] { return fenced.load(); }));
        rig.mount.release();
        REQUIRE(ready(target, kReal));
        REQUIRE(ready(abort, kReal));
        REQUIRE(alpacacore::test::wait_until([&] { return rig.body_returned.load(); }));
    }
    CHECK(rig.mount.count(":Sd") == 1);  // the client's
    CHECK(rig.mount.count(":Sr") == 0);
    CHECK(rig.mount.count(":MS") == 0);
}

// Falsified by: zwo_telescope_driver.cpp send_move_axis_cap_stop() without its ownership return (the cap sends its
// stop once more after the client's own stop).
TEST_CASE("ZWO telescope clock - a client's MoveAxis stop just before the cap repeats its stop is the last one sent",
          "[zwo][telescope][unit][clock][moveaxis][interleaving]") {
    std::atomic<std::thread::id> cap{};
    Rig rig;
    alpacacore::vendor::zwo::seams_for_testing(*rig.driver).move_axis_cap_spawn.set(rig.spawn_hooked([&] {
        cap.store(std::this_thread::get_id());
    }));
    rig.connect();
    rig.driver->move_axis(0, 1.0);
    rig.mount.set_ignore_axis_stops(true);
    rig.mount.ignore_stops(1);
    // The cap's body waits on the clock too: a step between its time read and its wait would end its limit late.
    REQUIRE(rig.clock.wait_for_waiters(2, kReal));
    for (int i = 0; i < 60; ++i) rig.advance(1s);  // to the cap's limit: its first stop goes out in the last step
    REQUIRE(rig.mount.wait_for_count(":Q", 1, kReal));
    REQUIRE(rig.mount.count(":Qe") == 1);
    REQUIRE(rig.mount.jogging());
    // The stop check reads the time for its status, for its position, and then to judge whether to repeat the stop: the
    // client's stop lands in the last of the three.
    for (int i = 0; i < 3; ++i) rig.advance(250ms);  // the stop is repeated 1 s after it went out
    rig.driver_clock.arm(cap.load(), 3, [&] {
        rig.mount.set_ignore_axis_stops(false);
        rig.driver->move_axis(0, 0.0);
    });
    rig.advance(250ms);
    REQUIRE(alpacacore::test::wait_until([&] { return rig.body_returned.load(); }));
    CHECK(rig.mount.count(":Qe") == 2);  // the cap's one stop and the client's
    CHECK_FALSE(rig.mount.jogging());
    rig.advance(250ms);  // the next poll reads the mount at rest
    CHECK_FALSE(rig.driver->get_slewing());
}

// Falsified by: zwo_telescope_driver.cpp start_pending_stop_verify() without its connected_ check (a stop check starts
// on the lost link).
TEST_CASE("ZWO telescope clock - an AbortSlew that waits for a guide command while the link is lost checks no stop",
          "[zwo][telescope][unit][clock][interleaving]") {
    alpacacore::test::Latch sending;
    std::atomic<int> checks{0};
    Rig rig;
    const alpacacore::test::ReleaseLatchOnExit release{sending};
    auto& seams = alpacacore::vendor::zwo::seams_for_testing(*rig.driver);
    seams.goto_send.set([&](std::string_view label) {
        if (label == ":Mg") sending.block();
    });
    seams.stop_verify.set([&](std::string_view where) {
        if (where == "before_start") ++checks;
    });
    rig.connect();
    rig.driver->pulse_guide(0, 1000);
    REQUIRE(sending.wait_entered());
    auto& abort = rig.call([&] { rig.driver->abort_slew(); });
    // AbortSlew ends the pulse, then waits for the ":Mg" in flight.
    REQUIRE(alpacacore::test::wait_until([&] { return !rig.driver->get_is_pulse_guiding(); }));
    rig.lose_link();  // drops the status frame too
    REQUIRE_FALSE(rig.driver->get_connected());
    sending.release();
    REQUIRE(ready(abort, kReal));
    CHECK(alpacacore::test::error_code_of([&] { abort.get(); }) == AlpacaError::NotConnected);
    CHECK(checks.load() == 0);
    CHECK(rig.mount.count(":Q") == 0);
}

// Falsified by: zwo_telescope_driver.cpp refresh_cached_values() going on after the pair with connected_ false (the
// pass sends its optional queries for a client that has disconnected).
TEST_CASE("ZWO telescope clock - a poll pass whose client disconnects before the optional queries sends none of them",
          "[zwo][telescope][unit][clock][interleaving]") {
    const std::string at = GENERATE(":GU", ":GD", "stamp");
    CAPTURE(at);
    std::atomic<bool> raced{false};
    Rig rig;
    rig.hold_disconnects();
    rig.connect();
    const auto poll = rig.poll_thread();
    const int extras = rig.mount.count(":GZ");
    {
        // The wrapper traces a reply after it read it, before the poll uses it.
        alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Trace,
                                           [&](alpacacore::logging::LogLevel, std::string_view message) {
                                               if (std::this_thread::get_id() != poll || raced.load()) return;
                                               const auto race = [&] {
                                                   raced.store(true);
                                                   rig.start_disconnect();
                                               };
                                               if (at == "stamp") {
                                                   // After the pair the poll reads the time for its link check, then to
                                                   // stamp the sample.
                                                   if (message.rfind("CMD :GD", 0) == 0)
                                                       rig.driver_clock.arm(poll, 2, race);
                                               } else if (message.rfind("CMD " + at, 0) == 0) {
                                                   race();
                                               }
                                           });
        rig.advance(250ms);
        REQUIRE(raced.load());
    }
    CHECK_FALSE(rig.driver->get_connected());
    CHECK(rig.mount.count(":GZ") == extras);
    rig.finish_disconnect();
}

// Falsified by: zwo_telescope_driver.cpp refresh_cached_values() not reading poll_stop_ after the pair (the stopped
// pass counts its failed read and latches a fault).
TEST_CASE("ZWO telescope clock - a redundant Connected=true during a poll's failed position read latches no fault",
          "[zwo][telescope][unit][clock][interleaving]") {
    alpacacore::test::Latch stopping;
    std::atomic<bool> armed{false};
    std::atomic<int> faults{0};
    Rig rig;
    const alpacacore::test::ReleaseLatchOnExit release{stopping};
    alpacacore::vendor::zwo::seams_for_testing(*rig.driver).stop_verify.set([&](std::string_view where) {
        if (where == "poll_stop" && armed.exchange(false)) stopping.release();
    });
    rig.connect();
    const auto poll = rig.poll_thread();
    rig.mount.override_reply(":GD", "e1", 3);
    for (int i = 0; i < 2; ++i) rig.advance(250ms);
    REQUIRE(rig.driver->get_link_fault().empty());
    {
        std::atomic<bool> raced{false};
        alpacacore::test::CaseLogSink sink(
            alpacacore::logging::LogLevel::Trace, [&](alpacacore::logging::LogLevel, std::string_view message) {
                if (message.rfind("Mount communications compromised", 0) == 0) ++faults;
                if (std::this_thread::get_id() != poll || message.rfind("CMD :GD", 0) != 0 || raced.exchange(true)) {
                    return;
                }
                armed.store(true);
                rig.call([&] { rig.driver->set_connected(true); });
                stopping.block();  // until the redundant connect has asked the poll to stop
            });
        rig.clock.advance(250ms);          // the third failed read latches the fault
        REQUIRE(stopping.wait_entered());  // `raced` is set before the call is in rig.calls
        REQUIRE(alpacacore::test::wait_until([&] { return !rig.calls.empty() && ready(rig.calls.back()); }));
    }
    CHECK(faults.load() == 0);
    CHECK(rig.driver->get_connected());
}

// Falsified by: zwo_telescope_driver.cpp refresh_cached_values() without the telemetry_paused() return after the park
// status (the guide command waits behind the ":Gm").
TEST_CASE("ZWO telescope clock - a PulseGuide during a poll's park status read ends that poll before its last query",
          "[zwo][telescope][unit][clock][interleaving]") {
    Rig rig("AM5N", false);
    rig.mount.override_reply(":GMGE", "e1");  // no site, so the poll's last query is ":Gm"
    rig.connect();
    const auto poll = rig.poll_thread();
    const int last = rig.mount.count(":Gm");
    {
        std::atomic<bool> raced{false};
        alpacacore::test::CaseLogSink sink(
            alpacacore::logging::LogLevel::Trace, [&](alpacacore::logging::LogLevel, std::string_view message) {
                if (std::this_thread::get_id() == poll && message.rfind("CMD :Gps", 0) == 0 && !raced.exchange(true)) {
                    rig.driver->pulse_guide(0, 1000);
                }
            });
        rig.clock.advance(250ms);
        REQUIRE(rig.mount.wait_for_count(":Mgn", 1, kReal));
        REQUIRE(rig.clock.wait_for_waiters(2, kReal));  // the poll loop and the drain's step wait
    }
    CHECK(rig.driver->get_is_pulse_guiding());
    CHECK(rig.mount.count(":Gm") == last);
}

// Falsified by: zwo_telescope_driver.cpp run_pulse_task() not reading pulse_stopped() before each ":Mg" (the pulse
// goes out after the MoveAxis that ended it).
TEST_CASE("ZWO telescope clock - a MoveAxis stop between a guide pulse's start and its first command sends no pulse",
          "[zwo][telescope][unit][clock][interleaving]") {
    alpacacore::test::CountedBodies drains;
    std::atomic<int> starts{0};
    Rig rig;
    alpacacore::vendor::zwo::seams_for_testing(*rig.driver).pulse_spawn.set(drains.factory());
    rig.connect();
    {
        // The drain logs the pulse between its two checks, with no lock held.
        alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Info,
                                           [&](alpacacore::logging::LogLevel, std::string_view message) {
                                               if (message.rfind("PulseGuide exec", 0) != 0) return;
                                               ++starts;
                                               rig.driver->move_axis(1, 0.0);
                                           });
        rig.driver->pulse_guide(0, 1000);
        REQUIRE(drains.ended());
    }
    CHECK(starts.load() == 1);
    CHECK(rig.mount.count(":Mg") == 0);
    CHECK_FALSE(rig.driver->get_is_pulse_guiding());
}

namespace {

// Sends the ":Q#" of a stop, then cuts the TCP link behind it, so the read that follows meets the end of the link.
class LinkCutBehindStop {
public:
    LinkCutBehindStop() : previous_(alpacacore::util::send_syscall_for_testing().exchange(send)) {}
    ~LinkCutBehindStop() { alpacacore::util::send_syscall_for_testing().store(previous_); }
    LinkCutBehindStop(const LinkCutBehindStop&) = delete;
    LinkCutBehindStop& operator=(const LinkCutBehindStop&) = delete;

private:
    static ssize_t send(int fd, const void* data, std::size_t size, int flags) {
        const ssize_t sent = ::send(fd, data, size, flags);
        if (std::string_view(static_cast<const char*>(data), size) == ":Q#") ::shutdown(fd, SHUT_RDWR);
        return sent;
    }
    alpacacore::util::SendFn previous_;
};

}  // namespace

// The stops are blind. When the link ends right behind the last one, nothing says that the mount got it.
TEST_CASE(
    "ZWO telescope clock - a link that dies behind the Disconnect's MoveAxis stop owes it to the next Connect "
    "(#3904)",
    "[zwo][telescope][unit][clock][moveaxis][goto-safety]") {
    Rig rig;
    rig.connect();
    rig.driver->set_tracking(false);  // no ":Te" follows, so ":Q" is the last stop
    rig.driver->move_axis(0, 1.0);
    {
        const LinkCutBehindStop cut;
        REQUIRE_NOTHROW(rig.driver->set_connected(false));
    }
    REQUIRE_FALSE(rig.driver->get_connected());
    const auto before = rig.mount.commands().size();
    rig.connect();
    const auto sent = rig.mount.commands();
    const auto first = sent.begin() + static_cast<std::ptrdiff_t>(before);
    CHECK(std::find(first, sent.end(), ":Q") != sent.end());
}

// Falsified by: zwo_telescope_driver.cpp end_caps() cancelling the time limit of both axes.
TEST_CASE("ZWO telescope clock - a MoveAxis stop on one axis leaves the other axis its time limit (#3905)",
          "[zwo][telescope][unit][clock][moveaxis]") {
    const int stopped = GENERATE(0, 1);
    CAPTURE(stopped);
    Rig rig;
    rig.connect();
    rig.driver->move_axis(stopped, 1.0);
    rig.driver->move_axis(1 - stopped, 1.0);
    rig.driver->move_axis(stopped, 0.0);
    REQUIRE(rig.mount.jogging());
    for (int n = 0; n < 62 && rig.mount.jogging(); ++n) rig.advance(1s);
    CHECK_FALSE(rig.mount.jogging());
}

// Falsified by: zwo_telescope_driver.cpp slew_to_target() without its wait_for_slew().
TEST_CASE("ZWO telescope clock - SlewToTarget returns only once the mount is there", "[zwo][telescope][unit][clock]") {
    Rig rig;
    rig.connect();
    rig.mount.set_slew_duration(10s);
    rig.driver->set_target_right_ascension(6.0);
    rig.driver->set_target_declination(30.0);
    auto& slew = rig.call([&] { rig.driver->slew_to_target(); });
    REQUIRE(rig.mount.wait_for_count(":MS", 1, kReal));
    rig.await_poll_resumed();
    CHECK_FALSE(ready(slew));
    REQUIRE(rig.mount.slewing());
    rig.advance_until([&] { return ready(slew, 0ms); }, 250ms, 30s);
    REQUIRE(ready(slew, kReal));
    CHECK_NOTHROW(slew.get());
    CHECK_FALSE(rig.mount.slewing());
}

// Falsified by: zwo_telescope_driver.cpp stop_motion_before_close() counting only the jogs whose MoveAxis has returned.
TEST_CASE("ZWO telescope clock - a Disconnect stops a MoveAxis that was sent and has not returned (#3904)",
          "[zwo][telescope][unit][clock][moveaxis][goto-safety]") {
    const int axis = GENERATE(0, 1);
    CAPTURE(axis);
    Rig rig;
    alpacacore::test::Latch sent;
    alpacacore::vendor::zwo::seams_for_testing(*rig.driver).initiator.set([&](std::string_view step) {
        if (step == "MoveAxis sent") sent.block();
    });
    rig.connect();
    auto& jog = rig.call([&] { rig.driver->move_axis(axis, 1.0); });
    REQUIRE(sent.wait_entered());
    REQUIRE(rig.mount.jogging());
    auto& disconnect = rig.call([&] { rig.driver->set_connected(false); });
    CHECK(rig.mount.wait_for_count(axis == 0 ? ":Qe" : ":Qn", 1, kReal));
    CHECK(alpacacore::test::wait_until([&] { return !rig.mount.jogging(); }, kReal));
    sent.release();
    REQUIRE(ready(jog, kReal));
    REQUIRE(ready(disconnect, kReal));
}

// #4411: the status poll wakes while a Disconnect has ended the connection and has not stopped the MoveAxis yet. The
// poll ends and leaves the link to the Disconnect, whose stop goes out.
// Falsified by: zwo_telescope_driver.cpp release_lost_link() closing the link whenever Connected reads false.
TEST_CASE("ZWO telescope - a status poll that ends during a Disconnect leaves it the link for the stop (#4411)",
          "[zwo][telescope][unit][clock][moveaxis][goto-safety]") {
    Rig rig;
    rig.hold_disconnects();
    rig.connect();
    rig.driver->move_axis(0, 1.0);
    REQUIRE(rig.mount.jogging());
    rig.start_disconnect();
    REQUIRE_FALSE(rig.driver->get_connected());
    rig.advance(250ms);  // the poll wakes, sees Connected false and ends
    rig.finish_disconnect();
    CHECK(alpacacore::test::wait_until([&] { return !rig.mount.jogging(); }, kReal));
    CHECK(rig.mount.count(":Qe") == 1);
    const int stops = rig.mount.count(":Q");
    rig.connect();
    CHECK(rig.mount.count(":Q") == stops);  // nothing is owed
}

// #4411: a silent link is the poll's to close. Nobody sends a Disconnect, and discovery, which passes over an address
// that a link still holds, finds the mount again.
// Falsified by: zwo_telescope_driver.cpp start_poll_thread() without its release_lost_link().
TEST_CASE("ZWO telescope - the status poll frees the mount when its link goes silent (#4411)",
          "[zwo][telescope][unit][clock]") {
    Rig rig;
    rig.connect();
    namespace zwo = alpacacore::vendor::zwo;
    alpacacore::test::FakeUsbSerialTree tree;
    const auto found = [&] {
        return zwo::enumerate_zwo_mounts(500, tree.roots(), {"127.0.0.1", rig.mount.port()}).size();
    };
    REQUIRE(found() == 0);  // the link holds the address
    // No telemetry for longer than the loss bound: the link is lost, its socket still open.
    rig.advance(40s);
    REQUIRE_FALSE(rig.driver->get_connected());
    CHECK(alpacacore::test::wait_until([&] { return found() == 1; }));
}

// Falsified by: zwo_telescope_driver.cpp stop_motion_before_close() without its owe(): the mount ignored the limit's
// stops and can ignore the last one too.
TEST_CASE(
    "ZWO telescope clock - a Disconnect after a MoveAxis limit whose stop the mount ignored owes the stop (#4029)",
    "[zwo][telescope][unit][clock][moveaxis][goto-safety]") {
    Rig rig;
    rig.connect();
    rig.driver->set_tracking(false);
    rig.driver->move_axis(0, 1.0);
    rig.mount.set_ignore_axis_stops(true);
    rig.mount.ignore_stops(100);
    for (int n = 0; n < 62 && rig.mount.count(":Qe") == 0; ++n) rig.advance(1s);
    REQUIRE(rig.mount.wait_for_count(":Qe", 1, kReal));
    REQUIRE(rig.mount.jogging());
    auto& disconnect = rig.call([&] { rig.driver->set_connected(false); });
    rig.advance_until([&] { return ready(disconnect, 0ms); }, 250ms, 30s);
    REQUIRE(ready(disconnect, kReal));
    REQUIRE(rig.mount.jogging());
    rig.mount.set_ignore_axis_stops(false);
    rig.mount.ignore_stops(0);
    rig.connect();
    CHECK(alpacacore::test::wait_until([&] { return !rig.mount.jogging(); }, kReal));
}

namespace {

// A MoveAxis on RA whose time limit has sent its stop to a mount that moves on.
void run_into_ignored_limit(Rig& rig) {
    rig.connect();
    rig.driver->set_tracking(false);
    rig.driver->move_axis(0, 1.0);
    rig.mount.set_ignore_axis_stops(true);
    rig.mount.ignore_stops(100);
    for (int n = 0; n < 62 && rig.mount.count(":Qe") == 0; ++n) rig.advance(1s);
    REQUIRE(rig.mount.wait_for_count(":Qe", 1, kReal));
    REQUIRE(rig.mount.jogging());
}

// MoveAxis(0, rate), whose `command` does not go out: the call fails and the jog runs on.
void fail_move_axis(Rig& rig, double rate, const char* command) {
    const alpacacore::test::FailedZwoSend fail(command);
    CHECK_THROWS_AS(rig.driver->move_axis(0, rate), alpacacore::AlpacaException);
    REQUIRE(rig.mount.jogging());
}

}  // namespace

// #4029: a MoveAxis that cannot be sent gives the jog a new time limit, but does not verify the stop of the old one.
// Falsified by: zwo_telescope_driver.cpp retire_cap_locked() without its write to limit_stop_unverified_.
TEST_CASE(
    "ZWO telescope clock - a limit stop the mount ignored stays owed after a MoveAxis that cannot be sent (#4029)",
    "[zwo][telescope][unit][clock][moveaxis][goto-safety]") {
    using Case = std::pair<double, const char*>;
    // The rate, and the command of the MoveAxis that is lost: its stop, or the start of a renewal.
    const auto [rate, command] = GENERATE(Case{0.0, ":Qe#"}, Case{1.0, ":Me#"});
    const int times = GENERATE(1, 2);
    CAPTURE(rate, command, times);
    Rig rig;
    run_into_ignored_limit(rig);
    for (int n = 0; n < times; ++n) fail_move_axis(rig, rate, command);
    REQUIRE(rig.driver->get_connected());  // the lost command did not end the link
    rig.driver->set_connected(false);
    REQUIRE(rig.mount.jogging());
    rig.mount.set_ignore_axis_stops(false);
    rig.mount.ignore_stops(0);
    rig.connect();
    CHECK(alpacacore::test::wait_until([&] { return !rig.mount.jogging(); }, kReal));
}

// A MoveAxis that cannot be sent leaves no stop due when no time limit had begun one.
TEST_CASE("ZWO telescope clock - a MoveAxis that cannot be sent makes no stop due at the next Connect (#4029)",
          "[zwo][telescope][unit][clock][moveaxis][goto-safety]") {
    using Case = std::pair<double, const char*>;
    const auto [rate, command] = GENERATE(Case{0.0, ":Qe#"}, Case{1.0, ":Me#"});
    CAPTURE(rate, command);
    Rig rig;
    rig.connect();
    rig.driver->set_tracking(false);
    rig.driver->move_axis(0, 1.0);
    fail_move_axis(rig, rate, command);
    rig.driver->set_connected(false);
    REQUIRE_FALSE(rig.mount.jogging());
    const auto stops = rig.mount.count(":Q");
    rig.connect();
    CHECK(rig.mount.count(":Q") == stops);
}

// The next Connect sends no stop that nothing needs: a motion that another client started since would end. The mount
// can ignore the stop of a MoveAxis(0, 0) too, so that one is owed until the polls see the mount at rest (#4396).
// Falsified by: zwo_telescope_driver.cpp move_axis() without "limit_stop_unverified_[axis] = false" (the renewal),
// end_jog_locked() with a plain owe(), which no poll ends (the stop), or keep_move_axis_cap_outcome() without
// "limit_stop_unverified_[axis] = false" (the verified stop of the next time limit).
TEST_CASE("ZWO telescope clock - a MoveAxis that was sent ends what an ignored limit stop left owed (#4029)",
          "[zwo][telescope][unit][clock][moveaxis][goto-safety]") {
    const std::string end = GENERATE("stop", "renewal", "limit");
    CAPTURE(end);
    Rig rig;
    run_into_ignored_limit(rig);
    fail_move_axis(rig, 0.0, ":Qe#");
    rig.mount.set_ignore_axis_stops(false);
    rig.mount.ignore_stops(0);
    if (end == "limit") {
        std::string text;
        for (int n = 0; n < 300 && text.empty(); ++n) {
            REQUIRE(rig.clock.wait_for_waiters(2, kReal));  // the poll and the time limit
            rig.advance(250ms);
            alpacacore::test::error_code_of([&] { (void)rig.driver->get_slewing(); }, &text);
        }
        REQUIRE(text.find("the longest allowed; the driver stopped it") != std::string::npos);
    } else {
        REQUIRE_NOTHROW(rig.driver->move_axis(0, end == "stop" ? 0.0 : 1.0));
    }
    if (end == "stop") {
        for (int n = 0; n < 12; ++n) rig.advance(1s);
    }
    rig.driver->set_connected(false);
    REQUIRE_FALSE(rig.mount.jogging());
    const auto stops = rig.mount.count(":Q");
    rig.connect();
    CHECK(rig.mount.count(":Q") == stops);
}

// Falsified by: zwo_telescope_driver.cpp abort_slew() without its owe(): neither the AbortSlew nor the Disconnect
// reached the mount, and the GOTO runs on after the next Connect.
TEST_CASE("ZWO telescope clock - an AbortSlew and a Disconnect that cannot be sent leave the stop to the next Connect",
          "[zwo][telescope][unit][clock][goto-safety]") {
    Rig rig;
    rig.connect();
    rig.mount.set_slew_duration(60s);
    rig.driver->slew_to_coordinates_async(6.0, 30.0);
    REQUIRE(rig.mount.wait_for_count(":MS", 1, kReal));
    rig.await_poll_resumed();
    REQUIRE(rig.mount.slewing());
    {
        const alpacacore::test::FailedZwoSend fail(":Q#");
        CHECK(alpacacore::test::error_code_of([&] { rig.driver->abort_slew(); }) != 0);
        rig.driver->set_connected(false);
    }
    REQUIRE(rig.mount.slewing());
    rig.connect();
    CHECK(rig.mount.wait_for_count(":Q", 1, kReal));
    CHECK_FALSE(rig.mount.slewing());
}

// Falsified by: zwo_telescope_driver.cpp sync last resort without its end_jogs_sync_stopped(): the second stop ended
// the jog, and Slewing stays true.
TEST_CASE("ZWO telescope clock - the second stop of a Sync ends a MoveAxis that its first stop did not (#3905)",
          "[zwo][telescope][unit][clock][moveaxis]") {
    Rig rig;
    rig.mount.set_position(12.0, 45.0);
    rig.connect();
    rig.driver->move_axis(0, 1.0);
    rig.mount.override_reply(":SMMC", "e4", 2);  // the mount refuses a Sync while it moves
    rig.mount.ignore_stops(1);
    auto& sync = rig.call_on_clock([&] { rig.driver->sync_to_coordinates(12.0, 46.0); });
    rig.advance_until([&] { return ready(sync, 0ms); }, 200ms, 5s);
    REQUIRE(ready(sync, kReal));
    sync.get();
    REQUIRE(rig.mount.count(":Q") == 2);
    REQUIRE_FALSE(rig.mount.jogging());
    rig.advance(250ms);
    CHECK_FALSE(rig.driver->get_slewing());
}

// Falsified by: zwo_telescope_driver.cpp start_slew_to_coordinates() without its gate: the slew is refused later, after
// it has replaced the target.
TEST_CASE("ZWO telescope clock - a slew refused with Tracking off keeps the target", "[zwo][telescope][unit][clock]") {
    Rig rig;
    rig.connect();
    rig.driver->set_target_right_ascension(5.0);
    rig.driver->set_target_declination(10.0);
    rig.driver->set_tracking(false);
    CHECK(alpacacore::test::error_code_of([&] { rig.driver->slew_to_coordinates_async(6.0, 30.0); }) ==
          AlpacaError::InvalidOperation);
    CHECK(rig.driver->get_target_right_ascension() == 5.0);
    CHECK(rig.driver->get_target_declination() == 10.0);
}
