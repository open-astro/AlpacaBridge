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

// open-astro#575, iOptron: the async slew dispatch runs on the slew slot body
// (a non-null async_ctx), so a mount that answers ":MS1" with "0" (target
// rejected, e.g. below the altitude limit) is logged as "treating as no-op"
// and Slewing drops to false -- the client is told nothing. That soft-fail is
// exactly the "work fails after initiation" case of the completion-property
// contract: the next Slewing read must return an Alpaca error instead
// (contract reference in test_skywatcher_async_slew_failure.cpp).

#include <alpacacore/telescope_driver.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/vendor/ioptron/ioptron_protocol_wrapper.h>
#include <alpacacore/vendor/ioptron/ioptron_telescope_driver.h>
#include <errno.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <exception>
#include <functional>
#include <future>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <system_error>
#include <thread>
#include <vector>

#include "catch2_compat.h"
#include "concurrency_stress.h"  // settle_connected
#include "driver_rig.h"
#include "fake_ioptron_mount.h"
#include "fake_task_clock.h"
#include "send_fault_guard.h"
#include "telescope_settle_time_stress.h"

namespace {

using Clock = std::chrono::steady_clock;

alpacacore::vendor::ioptron::ConnectionInfo endpoint(int port) {
    alpacacore::vendor::ioptron::ConnectionInfo conn;
    conn.type = alpacacore::vendor::ioptron::ConnectionType::Network;
    conn.host = "127.0.0.1";
    conn.tcp_port = port;
    // NOT 200 like the other four vendors' #575 tests: iOptron's
    // read_response() sleeps 10ms after every character it reads, so the
    // fake's fixed-width :GEP/:GLS replies (21-24 bytes) alone cost
    // ~200-240ms even with an instant round trip on the wire (confirmed via
    // strace: the fake server's recv() of the request completes and its
    // reply is sent well under 1ms; the 200ms is spent entirely in this
    // driver's own per-character poll loop). 200ms made ensure_not_parked's
    // synchronous status refresh -- called before the #575 code path is even
    // reached -- time out on every run. test_ioptron_telescope.cpp's
    // loopback_endpoint() sees the same cost and avoids it by leaving this
    // at the 5000ms default; matching that here instead of the 200ms used by
    // the other vendors' fakes (whose replies are shorter / read
    // differently).
    conn.response_timeout_ms = 2000;
    return conn;
}

using alpacacore::test::wait_until;
using namespace std::chrono_literals;

using alpacacore::test::advance_polling;
using alpacacore::test::age_past_connect_grace;
using alpacacore::test::require_alpaca_error;

// Declare it before the driver: the driver's destructor joins the worker held here, and ~WorkerGate reports the order
// wait only once that worker is joined.
class WorkerGate {
public:
    void arm(bool reject_after_release = false, bool accept_second = false) {
        std::lock_guard<std::mutex> lock(mutex_);
        pause_next_ = true;
        entered_ = false;
        released_ = false;
        reject_after_release_ = reject_after_release;
        reject_applied_ = false;
        accept_second_ = accept_second;
    }

    // The paused (stale) worker turns rejection on once released; the second worker turns it off, and only after
    // the stale worker's rejection is on. Without that order the second worker's reset could land first and leave
    // its own GOTO rejected (CI, 2026-12-10).
    // Both waits are bounded, as Latch::block() is: a case whose REQUIRE fails while a worker is held here unwinds
    // into the driver's destructor, which joins that worker, so an unbounded wait hung the binary (#3149). A wait that
    // runs out is reported by name on the test thread: the hold by release(), the order wait by the destructor (#3618).
    void before_worker_lock(alpacacore::test::FakeIoptronMount& mount) {
        std::unique_lock<std::mutex> lock(mutex_);
        const int call = ++calls_;
        const bool pause = pause_next_;
        pause_next_ = false;
        if (pause) {
            entered_ = true;
            cv_.notify_all();
            if (!cv_.wait_for(lock, kHold, [&] { return released_; })) hold_timed_out_ = true;
        }
        const bool reject = pause && reject_after_release_;
        const bool accept = !pause && call == 2 && accept_second_;
        if (accept) {
            if (!cv_.wait_for(lock, kHold, [&] { return !reject_after_release_ || reject_applied_; })) {
                order_timed_out_ = true;
            }
        }
        lock.unlock();
        if (reject) {
            mount.set_reject_goto(true);
            std::lock_guard<std::mutex> applied(mutex_);
            reject_applied_ = true;
            cv_.notify_all();
        }
        if (accept) mount.set_reject_goto(false);
    }

    bool wait_until_entered() {
        std::unique_lock<std::mutex> lock(mutex_);
        return cv_.wait_for(lock, std::chrono::seconds(5), [&] { return entered_; });
    }

    void release() {
        bool late = false;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            released_ = true;
            late = hold_timed_out_;
            cv_.notify_all();
        }
        if (late) FAIL_CHECK("WorkerGate: the held worker ran on after its 20 s hold, before release()");
    }

    ~WorkerGate() {
        bool late = false;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            late = order_timed_out_;
        }
        if (late) FAIL_CHECK("WorkerGate: the second worker waited 20 s for the stale worker's rejection");
    }

private:
    static constexpr std::chrono::seconds kHold{20};  // long: a loaded runner can deschedule the releasing thread
    std::mutex mutex_;
    std::condition_variable cv_;
    int calls_ = 0;
    bool pause_next_ = false;
    bool reject_after_release_ = false;
    bool reject_applied_ = false;
    bool accept_second_ = false;
    bool entered_ = false;
    bool released_ = false;
    bool hold_timed_out_ = false;
    bool order_timed_out_ = false;
};

class SlewHandoffGate {
public:
    void before_lock() {
        std::lock_guard<std::mutex> lock(mutex_);
        ++attempts_;
        cv_.notify_all();
    }

    void before_reap() {
        std::unique_lock<std::mutex> lock(mutex_);
        ++reaps_;
        cv_.notify_all();
        if (reaps_ == 1) {
            first_reap_entered_ = true;
            cv_.notify_all();
            // Bounded as WorkerGate's hold is, so a case that fails before release_first() cannot hang (#3149);
            // release_first() reports a hold that ran out (#3618).
            if (!cv_.wait_for(lock, std::chrono::seconds(20), [&] { return release_first_; })) first_timed_out_ = true;
        }
    }

    bool wait_for_attempts(int count, std::chrono::milliseconds timeout) {
        std::unique_lock<std::mutex> lock(mutex_);
        return cv_.wait_for(lock, timeout, [&] { return attempts_ >= count; });
    }

    bool wait_for_first_reap(std::chrono::milliseconds timeout) {
        std::unique_lock<std::mutex> lock(mutex_);
        return cv_.wait_for(lock, timeout, [&] { return first_reap_entered_; });
    }

    bool wait_for_reaps(int count, std::chrono::milliseconds timeout) {
        std::unique_lock<std::mutex> lock(mutex_);
        return cv_.wait_for(lock, timeout, [&] { return reaps_ >= count; });
    }

    void release_first() {
        bool late = false;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            release_first_ = true;
            late = first_timed_out_;
            cv_.notify_all();
        }
        if (late) FAIL_CHECK("SlewHandoffGate: the first reap ran on after its 20 s hold, before release_first()");
    }

private:
    std::mutex mutex_;
    std::condition_variable cv_;
    int attempts_ = 0;
    int reaps_ = 0;
    bool first_reap_entered_ = false;
    bool release_first_ = false;
    bool first_timed_out_ = false;
};

// Threw only for the driver-specific DriverException (0x500) the #575 contract
// requires; any other code is ThrewOther, so a changed code fails the tests.
enum class SlewingRead : std::uint8_t { True, False, Threw, ThrewOther };

SlewingRead read_slewing(alpacacore::TelescopeDriver& driver, std::string* message = nullptr) {
    try {
        return driver.get_slewing() ? SlewingRead::True : SlewingRead::False;
    } catch (const alpacacore::AlpacaException& ex) {
        if (message) *message = ex.what();
        return ex.error_code() == alpacacore::AlpacaError::DriverException ? SlewingRead::Threw
                                                                           : SlewingRead::ThrewOther;
    }
}

// Steps the driver's clock until Slewing reads false: the 2 s post-dispatch override and the status-cache
// age both run on it, so the virtual 20 s the old real-time wait allowed costs no real time.
bool advance_until_not_slewing(alpacacore::TelescopeDriver& driver, alpacacore::test::FakeTaskClock& clock) {
    const auto deadline = clock.now() + std::chrono::seconds(20);
    while (read_slewing(driver) != SlewingRead::False) {
        if (clock.now() >= deadline) return false;
        advance_polling(clock, std::chrono::milliseconds(100));
    }
    return true;
}

}  // namespace

TEST_CASE("iOptron async - a GOTO the mount rejects surfaces through Slewing instead of a silent no-op (#575)",
          "[ioptron][telescope][async][slewfailure]") {
    alpacacore::test::FakeIoptronMount mount("0012", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    alpacacore::test::FakeTaskClock clock;
    auto driver = alpacacore::vendor::ioptron::create_ioptron_telescope(0, endpoint(mount.port()), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));

    mount.set_reject_goto(true);
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(5.5, 20.0));
    REQUIRE(wait_until([&] { return mount.count(":MS1#") >= 1; }, 5s));  // the dispatch ran on the task

    // Today: "Slew rejected by mount - treating as no-op for async slew" in
    // the log, Slewing=false to the client. Must read as an error.
    std::string message;
    REQUIRE(wait_until([&] { return read_slewing(*driver, &message) == SlewingRead::Threw; }, 10s));
    CHECK_FALSE(message.empty());
    CHECK(message.find("Slew") != std::string::npos);
    CHECK(read_slewing(*driver) == SlewingRead::Threw);  // preserved, not one-shot

    // A retried initiator the mount accepts clears it.
    mount.set_reject_goto(false);
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(5.5, 20.0));
    REQUIRE(wait_until([&] { return mount.count(":MS1#") >= 2; }, 5s));
    const SlewingRead after_retry = read_slewing(*driver);
    CHECK((after_retry == SlewingRead::True || after_retry == SlewingRead::False));
    REQUIRE(advance_until_not_slewing(*driver, clock));
    driver->set_connected(false);
}

TEST_CASE("iOptron async - AbortSlew clears a stored slew failure (#575)", "[ioptron][telescope][async][slewfailure]") {
    alpacacore::test::FakeIoptronMount mount("0012", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    alpacacore::test::FakeTaskClock clock;
    auto driver = alpacacore::vendor::ioptron::create_ioptron_telescope(0, endpoint(mount.port()), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));

    mount.set_reject_goto(true);
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(5.5, 20.0));
    REQUIRE(wait_until([&] { return read_slewing(*driver) == SlewingRead::Threw; }, 10s));

    REQUIRE_NOTHROW(driver->abort_slew());
    CHECK(alpacacore::test::slewing_ends_verified(*driver, clock));
    driver->set_connected(false);
}

TEST_CASE("iOptron async AltAz retry clears its prior error before worker preparation",
          "[ioptron][telescope][async][slewfailure]") {
    alpacacore::test::FakeIoptronMount mount("0012", 0.0);
    REQUIRE(mount.ok());
    WorkerGate gate;
    alpacacore::test::FakeTaskClock clock;
    auto driver = alpacacore::vendor::ioptron::create_ioptron_telescope_with_slew_worker_hook(
        0, endpoint(mount.port()), [&] { gate.before_worker_lock(mount); }, 45.0, -122.0, {}, {}, clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    wait_for_ioptron_connect_parked(clock);

    mount.set_reject_goto(true);
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(5.5, 20.0));
    REQUIRE(wait_until([&] { return read_slewing(*driver) == SlewingRead::Threw; }, 10s));

    require_alpaca_error([&] { driver->slew_to_alt_az_async(91.0, 90.0); }, alpacacore::AlpacaError::InvalidValue);
    CHECK(read_slewing(*driver) == SlewingRead::Threw);

    mount.set_reject_goto(false);
    mount.set_system_status(0);     // an Alt/Az slew needs Tracking off (#1377)
    age_past_connect_grace(clock);  // past the connect fast-cache grace and the status TTL
    gate.arm();
    REQUIRE_NOTHROW(driver->slew_to_alt_az_async(30.0, 90.0));
    const bool worker_paused = gate.wait_until_entered();
    if (!worker_paused) gate.release();
    REQUIRE(worker_paused);
    CHECK(read_slewing(*driver) == SlewingRead::True);
    gate.release();
    REQUIRE(wait_until([&] { return mount.count(":MS1#") >= 2; }, 5s));
    REQUIRE(advance_until_not_slewing(*driver, clock));
    driver->set_connected(false);
}

TEST_CASE("iOptron async - a stale worker cannot publish over a newer accepted slew",
          "[ioptron][telescope][async][slewfailure]") {
    alpacacore::test::FakeIoptronMount mount("0012", 0.0);
    REQUIRE(mount.ok());
    WorkerGate gate;
    gate.arm(/*reject_after_release=*/true, /*accept_second=*/true);
    alpacacore::test::FakeTaskClock clock;
    auto driver = alpacacore::vendor::ioptron::create_ioptron_telescope_with_slew_worker_hook(
        0, endpoint(mount.port()), [&] { gate.before_worker_lock(mount); }, std::nullopt, std::nullopt, {}, {}, clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));

    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(5.5, 20.0));
    const bool worker_paused = gate.wait_until_entered();
    if (!worker_paused) gate.release();
    REQUIRE(worker_paused);
    std::exception_ptr retry_error;
    std::thread retry([&] {
        try {
            driver->slew_to_coordinates_async(6.5, 25.0);
        } catch (...) {
            retry_error = std::current_exception();
        }
    });
    const bool newer_target_published = wait_until([&] { return driver->get_target_right_ascension() == 6.5; }, 5s);
    gate.release();
    retry.join();
    REQUIRE(newer_target_published);
    if (retry_error) std::rethrow_exception(retry_error);

    REQUIRE(wait_until([&] { return mount.count(":MS1#") >= 1; }, 5s));
    CHECK(mount.count(":MS1#") == 1);
    REQUIRE(advance_until_not_slewing(*driver, clock));
    driver->set_connected(false);
}

// Decision 0006 rule 3: a newer SlewToCoordinatesAsync supersedes the body in flight and returns without joining it.
// The older body is held before it takes the operation lock; once released it sends nothing (its claim is lost), so
// the newer GOTO is the only and last :MS1# (open-astro#768).
// Falsified by: ioptron_telescope_driver.cpp start_slew_body() calling reap_slew_dispatch() before slew_.start().
TEST_CASE("iOptron async - a newer slew supersedes the body in flight without joining it",
          "[ioptron][telescope][async][slewfailure]") {
    alpacacore::test::FakeIoptronMount mount("0012", 0.0);
    REQUIRE(mount.ok());
    WorkerGate gate;
    gate.arm();
    std::atomic<int> bodies_returned{0};  // before the driver, whose slot joins the threads that set it
    alpacacore::test::FakeTaskClock clock;
    auto driver = alpacacore::vendor::ioptron::create_ioptron_telescope_with_slew_worker_hook(
        0, endpoint(mount.port()), [&] { gate.before_worker_lock(mount); }, std::nullopt, std::nullopt, {}, {}, clock);
    alpacacore::vendor::ioptron::seams_for_testing(*driver).slew_spawn.set([&](std::function<void()> run) {
        return std::thread([run = std::move(run), &bodies_returned] {
            run();
            bodies_returned.fetch_add(1);
        });
    });
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));

    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(5.5, 20.0));
    const bool worker_paused = gate.wait_until_entered();
    if (!worker_paused) gate.release();
    REQUIRE(worker_paused);

    std::mutex done_mutex;
    std::condition_variable done_cv;
    bool newer_returned = false;
    std::exception_ptr newer_error;
    std::thread newer([&] {
        try {
            driver->slew_to_coordinates_async(6.5, 25.0);
        } catch (...) {
            newer_error = std::current_exception();
        }
        std::lock_guard<std::mutex> lock(done_mutex);
        newer_returned = true;
        done_cv.notify_all();
    });
    bool returned_while_held = false;
    {
        std::unique_lock<std::mutex> lock(done_mutex);
        returned_while_held = done_cv.wait_for(lock, std::chrono::seconds(3), [&] { return newer_returned; });
    }
    gate.release();
    newer.join();
    CHECK(returned_while_held);
    if (newer_error) std::rethrow_exception(newer_error);

    REQUIRE(wait_until([&] { return bodies_returned.load() == 2; }, 5s));
    // The superseded body wrote nothing: no stored failure, the newer target stands.
    CHECK(read_slewing(*driver) != SlewingRead::Threw);
    CHECK(driver->get_target_right_ascension() == 6.5);
    driver->set_connected(false);
    const auto log = mount.commands();
    CHECK(mount.count(":MS1#") == 1);
    std::string last_target;
    for (const auto& cmd : log) {
        if (cmd.rfind(":SRA", 0) == 0) last_target = cmd;
        if (cmd == ":MS1#") break;
    }
    CHECK(last_target == ":SRA035100000#");  // 6.5 h in 0.01 arcsec: the newer target
}

// open-astro#768 with the older body inside its :MS1# exchange: the newer initiator claims only under the operation
// lock that body holds, so the older GOTO lands first and the newer target is the one the last :MS1# carries.
// Falsified by: ioptron_telescope_driver.cpp run_slew_body() taking the motion claim check out from under the
// operation lock, or dispatch_slew_command_locked() releasing the operation lock between :SRA and :MS1#.
TEST_CASE("iOptron async - a superseded GOTO already on the wire lands before the newer one",
          "[ioptron][telescope][async][slewfailure]") {
    alpacacore::test::FakeIoptronMount mount("0012", 0.0);
    REQUIRE(mount.ok());
    alpacacore::test::FakeTaskClock clock;
    auto driver = alpacacore::vendor::ioptron::create_ioptron_telescope(0, endpoint(mount.port()), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));

    mount.set_command_reply_delay(":MS1#", std::chrono::milliseconds(300));
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(5.5, 20.0));
    REQUIRE(wait_until([&] { return mount.count(":MS1#") >= 1; }, 5s));  // the older body is in its exchange
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(6.5, 25.0));
    REQUIRE(wait_until([&] { return mount.count(":MS1#") >= 2; }, 5s));
    mount.set_command_reply_delay(":MS1#", std::chrono::milliseconds(0));
    driver->set_connected(false);

    const auto log = mount.commands();
    std::vector<std::string> goto_targets;  // the :SRA each :MS1# carried, in wire order
    std::string last_target;
    for (const auto& cmd : log) {
        if (cmd.rfind(":SRA", 0) == 0) last_target = cmd;
        if (cmd == ":MS1#") goto_targets.push_back(last_target);
    }
    REQUIRE(goto_targets.size() == 2);
    CHECK(goto_targets[0] == ":SRA029700000#");  // 5.5 h
    CHECK(goto_targets[1] == ":SRA035100000#");  // 6.5 h
}

TEST_CASE("iOptron - rejected synchronous GOTO clears the prior async failure",
          "[ioptron][telescope][async][slewfailure]") {
    alpacacore::test::FakeIoptronMount mount("0012", 0.0);
    REQUIRE(mount.ok());
    alpacacore::test::FakeTaskClock clock;
    auto driver = alpacacore::vendor::ioptron::create_ioptron_telescope(0, endpoint(mount.port()), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));

    mount.set_reject_goto(true);
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(5.5, 20.0));
    REQUIRE(wait_until([&] { return read_slewing(*driver) == SlewingRead::Threw; }, 10s));

    try {
        driver->slew_to_coordinates(6.5, 25.0);
        FAIL("Synchronous SlewToCoordinates returned after the mount refused the target");
    } catch (const alpacacore::AlpacaException& ex) {
        CHECK(ex.error_code() == alpacacore::AlpacaError::DriverException);
        CHECK(std::string(ex.what()).find("Slew rejected by mount") != std::string::npos);
    }
    mount.set_reject_goto(false);
    CHECK(read_slewing(*driver) == SlewingRead::False);
    driver->set_connected(false);
}

TEST_CASE("iOptron - MoveAxis clears a superseded dispatch before its stale worker returns",
          "[ioptron][telescope][async][slewfailure]") {
    alpacacore::test::FakeIoptronMount mount("0012", 0.0);
    REQUIRE(mount.ok());
    WorkerGate gate;
    gate.arm();
    alpacacore::test::FakeTaskClock clock;
    auto driver = alpacacore::vendor::ioptron::create_ioptron_telescope_with_slew_worker_hook(
        0, endpoint(mount.port()), [&] { gate.before_worker_lock(mount); }, std::nullopt, std::nullopt, {}, {}, clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));

    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(0.001, 0.0));
    const bool worker_paused = gate.wait_until_entered();
    if (!worker_paused) gate.release();
    REQUIRE(worker_paused);

    REQUIRE_NOTHROW(driver->move_axis(0, 0.0));
    gate.release();
    REQUIRE(wait_until([&] { return read_slewing(*driver) == SlewingRead::False; }, 2s));
    driver->set_connected(false);  // joins the stale dispatch before checking the wire
    CHECK(mount.count(":MS1#") == 0);
    CHECK(mount.count(":Z") == 0);  // a ghost GOTO must not trigger the HAE16 RA trim
}

// Issue #2522 (the #2263 policy): an async GOTO claims both axes, so a MoveAxis on either axis, a jog or a stop, ends
// a dispatch body that has not sent its :MS1# yet. The case waits for the body to return on its own before it stops
// the jog or disconnects, so neither of those is what ends it.
// Falsified by: ioptron_telescope_driver.cpp move_axis_under_lock() claiming nothing for a non-zero rate (the jog
// legs fail), or cancelling nothing for a zero rate (the stop legs fail).
TEST_CASE("iOptron motion owner - a MoveAxis on either axis supersedes an async GOTO not yet dispatched (#2522)",
          "[ioptron][telescope][async][motion-owner]") {
    for (const int axis : {0, 1}) {
        for (const bool jog : {false, true}) {
            CAPTURE(axis, jog);
            alpacacore::test::FakeIoptronMount mount("0012", 0.0);
            REQUIRE(mount.ok());
            WorkerGate gate;
            gate.arm();
            std::atomic<bool> body_returned{false};  // before the driver, whose slot joins the thread that sets it
            alpacacore::test::FakeTaskClock clock;
            auto driver = alpacacore::vendor::ioptron::create_ioptron_telescope_with_slew_worker_hook(
                0, endpoint(mount.port()), [&] { gate.before_worker_lock(mount); }, std::nullopt, std::nullopt, {}, {},
                clock);
            alpacacore::vendor::ioptron::seams_for_testing(*driver).slew_spawn.set([&](std::function<void()> run) {
                return std::thread([run = std::move(run), &body_returned] {
                    run();
                    body_returned.store(true);
                });
            });
            REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));

            REQUIRE_NOTHROW(driver->slew_to_coordinates_async(0.001, 0.0));
            const bool worker_paused = gate.wait_until_entered();
            if (!worker_paused) gate.release();
            REQUIRE(worker_paused);

            REQUIRE_NOTHROW(driver->move_axis(axis, jog ? driver->get_axis_rate_range(axis).first : 0.0));
            gate.release();
            REQUIRE(wait_until([&] { return body_returned.load(); }, 5s));
            CHECK(mount.count(":MS1#") == 0);
            CHECK(mount.count(":Z") == 0);  // no ghost GOTO, so no HAE16 RA trim either
            if (jog) driver->move_axis(axis, 0.0);
            driver->set_connected(false);
        }
    }
}

TEST_CASE("iOptron async - a newer initiator cannot be reaped by an older handoff",
          "[ioptron][telescope][async][slewfailure]") {
    alpacacore::test::FakeIoptronMount mount("0012", 0.0);
    REQUIRE(mount.ok());
    WorkerGate worker_gate;
    worker_gate.arm();
    SlewHandoffGate handoff;
    alpacacore::test::FakeTaskClock clock;
    auto driver = alpacacore::vendor::ioptron::create_ioptron_telescope_with_slew_worker_hook(
        0, endpoint(mount.port()), [&] { worker_gate.before_worker_lock(mount); }, 45.0, -122.0,
        [&] { handoff.before_reap(); }, [&] { handoff.before_lock(); }, clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));

    std::exception_ptr older_error;
    std::exception_ptr newer_error;
    std::jthread older;
    std::jthread newer;
    struct ReleaseGate {
        SlewHandoffGate& handoff;
        WorkerGate& worker;
        ~ReleaseGate() {
            handoff.release_first();
            worker.release();
        }
    } release_gate{handoff, worker_gate};

    older = std::jthread([&] {
        try {
            driver->slew_to_coordinates_async(5.5, 20.0);
        } catch (...) {
            older_error = std::current_exception();
        }
    });
    REQUIRE(handoff.wait_for_attempts(1, std::chrono::seconds(5)));
    REQUIRE(handoff.wait_for_first_reap(std::chrono::seconds(5)));

    std::atomic<bool> newer_call_started{false};
    newer = std::jthread([&] {
        newer_call_started.store(true, std::memory_order_release);
        try {
            driver->slew_to_coordinates_async(6.5, 25.0);
        } catch (...) {
            newer_error = std::current_exception();
        }
    });
    REQUIRE(wait_until([&] { return newer_call_started.load(std::memory_order_acquire); }, 5s));
    REQUIRE(handoff.wait_for_attempts(2, std::chrono::seconds(5)));
    CHECK_FALSE(handoff.wait_for_reaps(2, std::chrono::milliseconds(100)));
    CHECK(driver->get_target_right_ascension() == 5.5);

    handoff.release_first();
    REQUIRE(handoff.wait_for_reaps(2, std::chrono::seconds(5)));
    REQUIRE(worker_gate.wait_until_entered());
    worker_gate.release();
    older.join();
    newer.join();
    if (older_error) std::rethrow_exception(older_error);
    if (newer_error) std::rethrow_exception(newer_error);

    CHECK(driver->get_target_right_ascension() == 6.5);
    REQUIRE(wait_until([&] { return mount.count(":MS1#") >= 1; }, 5s));
    REQUIRE(advance_until_not_slewing(*driver, clock));
    driver->set_connected(false);
}

// open-astro#763: the driver never rewrites the mount's own limits. A GOTO the
// firmware refuses (user altitude limit +00 here) is reported and not retried
// after lowering :SAL / :SMT.
TEST_CASE("iOptron - a refused GOTO never writes the altitude limit or meridian treatment (#763)",
          "[ioptron][telescope][slewfailure]") {
    // A refusal taken as success runs the synchronous slew, which waits on a clock this case never steps (#3149).
    alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    alpacacore::test::FakeIoptronMount mount("0012", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    alpacacore::test::FakeTaskClock clock;
    auto driver = alpacacore::vendor::ioptron::create_ioptron_telescope(0, endpoint(mount.port()), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));

    mount.set_reject_normal_goto(true);  // :MS2# would be accepted: a re-aim shows (#2395)
    require_alpaca_error([&] { driver->slew_to_coordinates(5.5, 20.0); }, alpacacore::AlpacaError::DriverException);
    const int goto_attempts = mount.count(":MS1#");
    CHECK(goto_attempts == 1);  // no retry after a limit rewrite

    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(5.5, 20.0));
    REQUIRE(wait_until([&] { return mount.count(":MS1#") >= goto_attempts + 1; }, 5s));
    REQUIRE(wait_until([&] { return read_slewing(*driver) == SlewingRead::Threw; }, 10s));
    CHECK(mount.count(":MS1#") == goto_attempts + 1);

    REQUIRE_NOTHROW(driver->abort_slew());
    driver->set_connected(false);

    CHECK(mount.count(":SAL") == 0);
    CHECK(mount.count(":SMT") == 0);
    CHECK(mount.count(":MS2#") == 0);
}

namespace {

// Runs `call` on another thread and steps the fake clock until it returns, so a synchronous slew (which waits on the
// task clock) ends instead of hanging. Each step lets the poll finish its tick, and `on_step` (if any) sees the virtual
// time stepped so far. Returns what it threw, or null.
std::exception_ptr run_stepping_clock(alpacacore::test::FakeTaskClock& clock, const std::function<void()>& call,
                                      const std::function<void(std::chrono::nanoseconds)>& on_step = {}) {
    const auto began = clock.now();
    auto done = std::async(std::launch::async, [&]() -> std::exception_ptr {
        try {
            call();
        } catch (...) {
            return std::current_exception();
        }
        return nullptr;
    });
    for (int i = 0; i < 2000 && done.wait_for(std::chrono::milliseconds(5)) != std::future_status::ready; ++i) {
        advance_polling(clock, std::chrono::milliseconds(500));
        if (on_step) on_step(clock.now() - began);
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

bool contains(const std::string& text, const std::string& part) { return text.find(part) != std::string::npos; }

// Captures the iOptron log lines with their level, for decision 0007 rule 9 checks.
class IoptronLogCapture {
public:
    IoptronLogCapture() {
        alpacacore::logging::set_log_level(alpacacore::logging::LogLevel::Info);
        alpacacore::logging::set_log_sink(
            [this](alpacacore::logging::LogLevel level, std::string_view component, std::string_view message) {
                if (component != "iOptron") return;
                std::lock_guard<std::mutex> lock(mutex_);
                lines_.push_back({level, std::string(message)});
            });
    }
    ~IoptronLogCapture() {
        alpacacore::logging::set_log_sink(previous_sink_);
        alpacacore::logging::set_log_level(previous_level_);
    }
    IoptronLogCapture(const IoptronLogCapture&) = delete;
    IoptronLogCapture& operator=(const IoptronLogCapture&) = delete;
    int count(alpacacore::logging::LogLevel level, const std::string& text) {
        std::lock_guard<std::mutex> lock(mutex_);
        return static_cast<int>(std::count_if(lines_.begin(), lines_.end(), [&](const auto& line) {
            return line.first == level && line.second.find(text) != std::string::npos;
        }));
    }

private:
    alpacacore::logging::LogSink previous_sink_ = alpacacore::logging::get_log_sink();
    alpacacore::logging::LogLevel previous_level_ = alpacacore::logging::get_log_level();
    std::mutex mutex_;
    std::vector<std::pair<alpacacore::logging::LogLevel, std::string>> lines_;
};

// A synthetic test site (the equator at Greenwich), for the Alt/Az conversions only.
std::unique_ptr<alpacacore::TelescopeDriver> safety_driver(alpacacore::test::FakeIoptronMount& mount,
                                                           alpacacore::test::FakeTaskClock& clock) {
    return alpacacore::vendor::ioptron::create_ioptron_telescope_with_site(0, endpoint(mount.port()), 0.0, 0.0,
                                                                           std::nullopt, false, clock);
}

}  // namespace

TEST_CASE("iOptron clients can read and write SlewSettleTime concurrently and a landed slew waits its interval",
          "[ioptron][telescope][unit][fake][settle-time]") {
    alpacacore::test::FakeIoptronMount mount("0025", 0.0);
    REQUIRE(mount.ok());
    alpacacore::test::FakeTaskClock clock;
    auto driver = safety_driver(mount, clock);
    driver->set_connected(true);

    CHECK(alpacacore::test::concurrent_slew_settle_time_reads_are_valid(*driver));
    driver->set_slew_settle_time(60);
    const auto began = clock.now();
    const auto error = run_stepping_clock(clock, [&] { driver->slew_to_coordinates(5.5, 20.0); });
    REQUIRE_FALSE(error);
    CHECK(mount.count(":MS1#") == 1);
    CHECK(clock.now() - began >= 60s);
    driver->set_connected(false);
}

// Issue #2395 (AB-1): a GOTO the firmware refuses on :MS1# is an error from every initiator, and the driver never
// re-sends it as the counterweight-up :MS2#. In this fake mode :MS2# would be accepted and move the mount, so a
// regression shows as motion as well as in the command log.
TEST_CASE("iOptron goto-safety - a GOTO refused on :MS1# is never re-aimed counterweight-up (:MS2#)",
          "[ioptron][telescope][slewfailure][goto-safety]") {
    struct Initiator {
        const char* name;
        bool alt_az;
        bool async;
        std::function<void(alpacacore::TelescopeDriver&)> call;
    };
    const auto set_target = [](alpacacore::TelescopeDriver& d) {
        d.set_target_right_ascension(5.5);
        d.set_target_declination(20.0);
    };
    const std::vector<Initiator> initiators = {
        {"SlewToCoordinates", false, false, [](auto& d) { d.slew_to_coordinates(5.5, 20.0); }},
        {"SlewToCoordinatesAsync", false, true, [](auto& d) { d.slew_to_coordinates_async(5.5, 20.0); }},
        {"SlewToTarget", false, false,
         [&](auto& d) {
             set_target(d);
             d.slew_to_target();
         }},
        {"SlewToTargetAsync", false, true,
         [&](auto& d) {
             set_target(d);
             d.slew_to_target_async();
         }},
        {"SlewToAltAz", true, false, [](auto& d) { d.slew_to_alt_az(30.0, 90.0); }},
        {"SlewToAltAzAsync", true, true, [](auto& d) { d.slew_to_alt_az_async(30.0, 90.0); }},
    };
    for (const auto& initiator : initiators) {
        CAPTURE(initiator.name);
        alpacacore::test::FakeIoptronMount mount("0012", /*landing_ra_error_arcsec=*/0.0);
        REQUIRE(mount.ok());
        mount.set_position(1.0, 10.0);
        mount.set_reject_normal_goto(true);
        alpacacore::test::FakeTaskClock clock;
        auto driver = safety_driver(mount, clock);
        REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
        wait_for_ioptron_connect_parked(clock);
        if (initiator.alt_az) {
            mount.set_system_status(0);     // an Alt/Az slew needs Tracking off (#1377)
            age_past_connect_grace(clock);  // past the connect fast-cache grace and the status TTL
        }

        IoptronLogCapture logs;
        const std::exception_ptr error = run_stepping_clock(clock, [&] { initiator.call(*driver); });
        if (initiator.async) {
            CHECK_FALSE(error);
            std::string message;
            REQUIRE(wait_until([&] { return read_slewing(*driver, &message) == SlewingRead::Threw; }, 10s));
            // SlewToTargetAsync reports under the SlewToCoordinatesAsync label it forwards to.
            CHECK(contains(message, " failed: mount rejected the target"));
            // Decision 0007 rule 9: the client chose the target, so the refusal is INFO, never WARN.
            CHECK(logs.count(alpacacore::logging::LogLevel::Info, " failed: mount rejected the target") == 1);
            CHECK(logs.count(alpacacore::logging::LogLevel::Warn, "mount rejected the target") == 0);
        } else {
            int code = 0;
            const std::string message = message_of(error, &code);
            CHECK(code == alpacacore::AlpacaError::DriverException);
            CHECK(contains(message, "Slew rejected by mount"));
        }
        CHECK(mount.count(":MS1#") == 1);
        CHECK(mount.count(":MS2#") == 0);
        CHECK(mount.ra_hours() == Catch::Approx(1.0));  // nothing moved
        CHECK(mount.dec_degrees() == Catch::Approx(10.0));
        driver->set_connected(false);
    }
}

// Issue #2396 (AB-2): no reply to :MS1#, or a reply that is neither "1" nor "0", is not acceptance. When the status
// read after it shows no slew the GOTO fails, synchronous and async alike, and the mount is sent :Q#, so a GOTO
// that did arrive is stopped.
TEST_CASE("iOptron goto-safety - a GOTO with no reply that the mount did not start fails and stops the mount",
          "[ioptron][telescope][slewfailure][goto-safety]") {
    for (const std::string reply : {"", "x"}) {
        for (const bool async : {false, true}) {
            CAPTURE(reply, async);
            alpacacore::test::FakeIoptronMount mount("0012", /*landing_ra_error_arcsec=*/0.0);
            REQUIRE(mount.ok());
            mount.set_position(1.0, 10.0);
            alpacacore::test::FakeTaskClock clock;
            auto driver = safety_driver(mount, clock);
            REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
            mount.set_goto_reply(reply, /*moves=*/false);
            const int stops_before = mount.count(":Q#");

            const std::exception_ptr error = run_stepping_clock(clock, [&] {
                if (async) {
                    driver->slew_to_coordinates_async(5.5, 20.0);
                } else {
                    driver->slew_to_coordinates(5.5, 20.0);
                }
            });
            std::string message;
            if (async) {
                CHECK_FALSE(error);
                REQUIRE(wait_until([&] { return read_slewing(*driver, &message) == SlewingRead::Threw; }, 10s));
            } else {
                int code = 0;
                message = message_of(error, &code);
                CHECK(code == alpacacore::AlpacaError::DriverException);
            }
            CHECK(contains(message, reply.empty() ? "gave no reply to the GOTO" : "gave an unknown reply to the GOTO"));
            CHECK(contains(message, "the mount was sent a stop"));
            CHECK(mount.count(":MS1#") == 1);
            CHECK(mount.count(":Q#") == stops_before + 1);
            CHECK(mount.ra_hours() == Catch::Approx(1.0));
            driver->set_connected(false);
        }
    }
}

// Issue #2396 (AB-2): a GOTO the mount runs although its :MS1# reply was lost is confirmed by the status read
// after it (2, slewing): no stop, and Slewing reads true.
TEST_CASE("iOptron goto-safety - a GOTO with no reply that the mount runs is confirmed by its status",
          "[ioptron][telescope][slewfailure][goto-safety]") {
    alpacacore::test::FakeIoptronMount mount("0036", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_goto_tracks_off(true);  // an accepted GOTO reads status 2 until it is stopped
    alpacacore::test::FakeTaskClock clock;
    auto driver = safety_driver(mount, clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    wait_for_ioptron_connect_parked(clock);
    mount.set_goto_reply("", /*moves=*/true);
    const int stops_before = mount.count(":Q#");
    const int status_reads = mount.count(":GLS#");

    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(5.5, 20.0));
    // One :GLS# before the :MS1# (was the mount already moving?) and one after it (is it moving now?).
    REQUIRE(wait_until([&] { return mount.count(":MS1#") >= 1 && mount.count(":GLS#") > status_reads + 1; }, 10s));
    advance_polling(clock, std::chrono::seconds(6));  // past the dispatch window: the mount's status decides
    CHECK(read_slewing(*driver) == SlewingRead::True);
    CHECK(mount.count(":Q#") == stops_before);
    driver->abort_slew();
    driver->set_connected(false);
}

// Issue #2396 (AB-2): a status of 2 after an unanswered :MS1# confirms nothing when the mount was already moving
// before it (an earlier GOTO being retargeted, a Park, a #843 pulse that reads 2): the 2 may be that older motion. The
// GOTO fails and the mount is sent :Q#, not left to finish the old motion and read as landed at the new target.
TEST_CASE("iOptron goto-safety - an unanswered GOTO sent while the mount was already moving is not confirmed",
          "[ioptron][telescope][slewfailure][goto-safety]") {
    for (const bool async : {false, true}) {
        CAPTURE(async);
        alpacacore::test::FakeIoptronMount mount("0012", /*landing_ra_error_arcsec=*/0.0);
        REQUIRE(mount.ok());
        mount.set_position(1.0, 10.0);
        alpacacore::test::FakeTaskClock clock;
        auto driver = safety_driver(mount, clock);
        REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
        wait_for_ioptron_connect_parked(clock);
        mount.set_system_status(2);  // earlier motion still running
        mount.set_goto_reply("", /*moves=*/false);
        const int stops_before = mount.count(":Q#");

        const std::exception_ptr error = run_stepping_clock(clock, [&] {
            if (async) {
                driver->slew_to_coordinates_async(5.5, 20.0);
            } else {
                driver->slew_to_coordinates(5.5, 20.0);
            }
        });
        std::string message;
        if (async) {
            CHECK_FALSE(error);
            REQUIRE(wait_until([&] { return mount.count(":Q#") > stops_before; }, 10s));
            mount.set_system_status(1);  // the old motion ends
            REQUIRE(wait_until(
                [&] {
                    advance_polling(clock, std::chrono::milliseconds(100));
                    return read_slewing(*driver, &message) == SlewingRead::Threw;
                },
                10s));
        } else {
            int code = 0;
            message = message_of(error, &code);
            CHECK(code == alpacacore::AlpacaError::DriverException);
        }
        CHECK(contains(message, "gave no reply to the GOTO"));
        CHECK(contains(message, "the mount was sent a stop"));
        CHECK(mount.count(":Q#") == stops_before + 1);
        CHECK(mount.ra_hours() == Catch::Approx(1.0));
        mount.set_system_status(1);
        driver->set_connected(false);
    }
}

TEST_CASE("iOptron SlewToTarget returns after the mount lands on the stored coordinates",
          "[ioptron][telescope][goto-safety]") {
    alpacacore::test::FakeIoptronMount mount("0025", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_position(1.0, 10.0);
    alpacacore::test::FakeTaskClock clock;
    auto driver = safety_driver(mount, clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    wait_for_ioptron_connect_parked(clock);
    driver->set_target_right_ascension(5.5);
    driver->set_target_declination(20.0);

    // The poll is paused and its ticks run here, each while the caller waits on the clock (#3149). Stepped by
    // run_stepping_clock(), the poll's tick and the caller's end ran in either order on the last step: a tick after
    // the end cleared slew_in_progress_ again, so a SlewToTarget that returned with Slewing still true passed in 1 of 3
    // Mull runs. Now no tick runs after the caller's end, and the read below sees what the slew left.
    namespace io = alpacacore::vendor::ioptron;
    io::set_state_poll_paused_for_testing(*driver, true);
    std::atomic<bool> returned{false};
    std::exception_ptr error;
    std::thread caller([&] {
        try {
            driver->slew_to_target();
        } catch (...) {
            error = std::current_exception();
        }
        returned = true;
    });
    const auto caller_id = caller.get_id();
    for (int step = 0; step < 200 && !returned.load(); ++step) {
        if (!wait_until([&] { return returned.load() || clock.waiter_threads().count(caller_id) != 0; })) break;
        if (returned.load()) break;
        io::poll_state_now_for_testing(*driver);  // lands the GOTO once its 5 s window has closed
        clock.advance(std::chrono::milliseconds(250));
        static_cast<void>(clock.wait_for_woken_settled(std::chrono::seconds(5)));
    }
    if (!returned.load()) clock.drain_until([&] { return returned.load(); }, std::chrono::milliseconds(250), 10s);
    caller.join();
    REQUIRE_FALSE(error);
    CHECK(mount.count(":MS1#") == 1);
    CHECK(mount.ra_hours() == Catch::Approx(5.5));
    CHECK(mount.dec_degrees() == Catch::Approx(20.0));
    CHECK(read_slewing(*driver) == SlewingRead::False);
    driver->set_connected(false);
}

// Issue #2396 (AB-7 landing gate): a synchronous GOTO whose position settles far from the target (over 600 arcsec)
// is an error, not "position stabilized but target not reached"; a settle inside that is still a landing.
TEST_CASE("iOptron goto-safety - a synchronous GOTO that settles far from the target fails",
          "[ioptron][telescope][slewfailure][goto-safety]") {
    for (const double landing_error : {3600.0, 300.0}) {
        CAPTURE(landing_error);
        // HEM27: no final-approach trim, so the landing error stands.
        alpacacore::test::FakeIoptronMount mount("0025", landing_error);
        REQUIRE(mount.ok());
        alpacacore::test::FakeTaskClock clock;
        auto driver = safety_driver(mount, clock);
        REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));

        const int stops_before = mount.count(":Q#");
        const std::exception_ptr error = run_stepping_clock(clock, [&] { driver->slew_to_coordinates(5.5, 20.0); });
        if (landing_error > 600.0) {
            int code = 0;
            const std::string message = message_of(error, &code);
            CHECK(code == alpacacore::AlpacaError::DriverException);
            CHECK(contains(message, "SlewToCoordinates failed: the mount stopped"));
            CHECK(contains(message, "the mount was sent a stop"));
            CHECK(mount.count(":Q#") == stops_before + 1);
        } else {
            CHECK_FALSE(error);
        }
        CHECK(read_slewing(*driver) == SlewingRead::False);
        driver->set_connected(false);
    }
}

// Issue #2396: a synchronous GOTO the mount never finishes (status 2 past its deadline, #2769) fails, and the mount is
// sent :Q# so it does not keep moving after the throw. The slew state, hold included, ends with it, and so does the
// slewing status of the frame read before the stop: Slewing reads false at the throw, with no poll since (the stop
// pauses the poll, and Slewing is read on the GOTO's own thread as it throws).
// Falsified by: ioptron_telescope_driver.cpp:3334 fail_synchronous_slew() writing `is_slewing = 1` into the frame
// after the stop, or :3328 leaving `slew_in_progress_` true (Slewing reads true until the next poll).
TEST_CASE("iOptron goto-safety - a synchronous GOTO that times out stops the mount",
          "[ioptron][telescope][slewfailure][goto-safety]") {
    alpacacore::test::FakeIoptronMount mount("0012", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_goto_tracks_off(true);  // the accepted GOTO reads status 2 (slewing) until it is stopped
    alpacacore::test::FakeTaskClock clock;
    auto driver = safety_driver(mount, clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    const int stops_before = mount.count(":Q#");
    mount.set_on_command([&](const std::string& command) {
        if (command == ":Q#") alpacacore::vendor::ioptron::set_state_poll_paused_for_testing(*driver, true);
    });

    std::optional<SlewingRead> slewing_at_throw;
    const std::exception_ptr error = run_stepping_clock(clock, [&] {
        try {
            driver->slew_to_coordinates(5.5, 20.0);
        } catch (...) {
            slewing_at_throw = read_slewing(*driver);
            throw;
        }
    });
    int code = 0;
    const std::string message = message_of(error, &code);
    CHECK(code == alpacacore::AlpacaError::DriverException);
    CHECK(contains(message, "SlewToCoordinates timed out"));
    CHECK(contains(message, "the mount was sent a stop"));
    CHECK(mount.count(":Q#") == stops_before + 1);
    CHECK(slewing_at_throw == std::optional<SlewingRead>(SlewingRead::False));
    CHECK(read_slewing(*driver) == SlewingRead::False);
    mount.set_on_command({});
    alpacacore::vendor::ioptron::set_state_poll_paused_for_testing(*driver, false);
    driver->set_connected(false);
}

// Issue #2769: a synchronous GOTO waits for its own deadline, not the flat 300 s. From RA 0 h to RA 6 h at Dec -80
// under the fake mount's south pole site, the longest axis turn is 90 degrees (the Dec axis turns 20 over the pole),
// so the deadline is 2 x 90 / 6 + 10 = 40 s; the wait fails then and stops the mount.
TEST_CASE("iOptron GOTO deadline - a short synchronous GOTO that never arrives fails at its own deadline",
          "[ioptron][telescope][slewfailure][goto-safety]") {
    alpacacore::test::FakeIoptronMount mount("0012", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_goto_tracks_off(true);  // the accepted GOTO reads status 2 (slewing) until it is stopped
    mount.set_position(0.0, -80.0);
    alpacacore::test::FakeTaskClock clock;
    auto driver = safety_driver(mount, clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    const int stops_before = mount.count(":Q#");

    const auto began = clock.now();
    const std::exception_ptr error = run_stepping_clock(clock, [&] { driver->slew_to_coordinates(6.0, -80.0); });
    const auto waited = clock.now() - began;
    CHECK(contains(message_of(error), "SlewToCoordinates timed out"));
    CHECK(waited >= std::chrono::seconds(40));
    CHECK(waited < std::chrono::seconds(45));
    CHECK(mount.count(":Q#") == stops_before + 1);
    CHECK(std::abs(mount.ra_hours() - 6.0) < 1e-6);  // the fake landed at once; only its status said slewing
    CHECK(read_slewing(*driver) == SlewingRead::False);
    driver->set_connected(false);
}

// The maximum slewing speed can be lowered on the hand controller while connected: the GOTO reads :GSR# again, so the
// synchronous wait gets the 256x deadline (2 x 90 / 1.07 + 10 = 179 s), not the 40 s of the speed read at connect.
TEST_CASE("iOptron GOTO deadline - a synchronous GOTO follows a maximum slewing speed lowered after the connect",
          "[ioptron][telescope][slewfailure][goto-safety]") {
    alpacacore::test::FakeIoptronMount mount("0012", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_goto_tracks_off(true);  // the accepted GOTO reads status 2 (slewing) until it is stopped
    mount.set_position(0.0, -80.0);
    alpacacore::test::FakeTaskClock clock;
    auto driver = safety_driver(mount, clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    mount.set_max_slew_speed_reply("7#");

    const auto began = clock.now();
    const std::exception_ptr error = run_stepping_clock(clock, [&] { driver->slew_to_coordinates(6.0, -80.0); });
    const auto waited = clock.now() - began;
    CHECK(contains(message_of(error), "SlewToCoordinates timed out"));
    CHECK(waited >= std::chrono::seconds(178));
    CHECK(waited < std::chrono::seconds(184));
    driver->set_connected(false);
}

// Issue #3921: a synchronous slew whose GOTO something else ended returned as if it had arrived. It fails, and sends no
// stop into the motion that followed it (#2396). A new session is the shared scenario BlockingSlewEndsWithSession.
TEST_CASE("iOptron goto-safety - a synchronous GOTO that something else ended fails and sends no stop (#3921)",
          "[ioptron][telescope][slewfailure][goto-safety]") {
    alpacacore::test::FakeIoptronMount mount("0012", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_goto_tracks_off(true);  // an accepted GOTO reads status 2 (slewing) until it is stopped
    alpacacore::test::FakeTaskClock clock;
    auto driver = safety_driver(mount, clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));

    bool newer_goto = false;
    std::function<void()> end_it;
    SECTION("another client's GOTO") {
        newer_goto = true;
        end_it = [&] { driver->slew_to_coordinates_async(6.0, 25.0); };
    }
    SECTION("AbortSlew") {
        end_it = [&] { driver->abort_slew(); };
    }
    int stops_after = -1;
    const std::exception_ptr error = run_stepping_clock(clock, [&] {
        auto other = std::async(std::launch::async, [&] {
            // No REQUIRE off the test thread; the checks below catch a command that never ran.
            if (wait_until([&] { return mount.count(":MS1#") == 1; }, 10s)) {
                end_it();
                stops_after = mount.count(":Q#");
            }
        });
        const auto joined = [&] { other.get(); };
        try {
            driver->slew_to_coordinates(5.5, 20.0);
        } catch (...) {
            joined();
            throw;
        }
        joined();
    });
    int code = 0;
    const std::string message = message_of(error, &code);
    CAPTURE(message);
    CHECK(code == alpacacore::AlpacaError::InvalidOperation);
    // The newer GOTO goes out on its own thread, perhaps after the replaced call has returned.
    if (newer_goto) CHECK(wait_until([&] { return mount.count(":MS1#") == 2; }, 10s));
    CHECK(mount.count(":Q#") == stops_after);
    if (newer_goto) {
        CHECK(read_slewing(*driver) == SlewingRead::True);
        driver->abort_slew();
    }
    driver->set_connected(false);
}

// Issue #3921: Unpark on a mount that is not parked ended the claim of a running GOTO, and its deadline with it.
TEST_CASE("iOptron goto-safety - a GOTO keeps its deadline through an Unpark (#3921)",
          "[ioptron][telescope][slewfailure][goto-safety]") {
    alpacacore::test::FakeIoptronMount mount("0012", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    mount.set_goto_tracks_off(true);  // the accepted GOTO reads status 2 (slewing) until it is stopped
    alpacacore::test::FakeTaskClock clock;
    auto driver = safety_driver(mount, clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    driver->slew_to_coordinates_async(6.0, 25.0);
    REQUIRE(wait_until([&] { return mount.count(":MS1#") == 1; }, 10s));
    driver->unpark();
    const int stops = mount.count(":Q#");
    for (int i = 0; i < 1000 && mount.count(":Q#") == stops; ++i) {
        advance_polling(clock, std::chrono::milliseconds(500));
    }
    CHECK(mount.count(":Q#") > stops);
    driver->set_connected(false);
}

// Issue #3921: the poll ends slew_in_progress_ at the landing, before the blocking call returns. An Unpark in the
// settle time ended the slew's claim, so a slew that had arrived failed.
TEST_CASE(
    "iOptron goto-safety - an Unpark while a blocking slew settles ends neither the slew nor its settle time (#3921)",
    "[ioptron][telescope][slewfailure][goto-safety][settle-time]") {
    alpacacore::test::FakeIoptronMount mount("0025", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    alpacacore::test::FakeTaskClock clock;
    auto driver = safety_driver(mount, clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    driver->set_slew_settle_time(60);
    auto slew = alpacacore::test::async_on_clock(clock, [&] {
        try {
            driver->slew_to_coordinates(5.5, 20.0);
        } catch (const std::exception& e) {
            return std::string(e.what());
        }
        return std::string("arrived");
    });
    const auto returned = [&] { return slew.wait_for(std::chrono::seconds(0)) == std::future_status::ready; };
    // The fake lands a GOTO within seconds, so 25 s later the call waits out its settle time.
    for (int i = 0; i < 100; ++i) {
        advance_polling(clock, std::chrono::milliseconds(250));
    }
    CHECK(read_slewing(*driver) == SlewingRead::True);  // for SlewSettleTime (#3909)
    CHECK_FALSE(returned());
    CHECK_NOTHROW(driver->unpark());
    // Past the 2 s hold of the Unpark, and well inside the settle time: it moved nothing, so it ended nothing.
    for (int i = 0; i < 40; ++i) {
        advance_polling(clock, std::chrono::milliseconds(250));
    }
    CHECK(read_slewing(*driver) == SlewingRead::True);
    CHECK_FALSE(returned());
    for (int i = 0; i < 400 && !returned(); ++i) {
        advance_polling(clock, std::chrono::milliseconds(250));
    }
    CHECK(slew.get() == "arrived");
    driver->set_connected(false);
}

// Issue #2396: a failed position read is no landing sample, and three in a row fail a synchronous slew. The mount is
// sent :Q# once, so it does not keep moving after the throw.
TEST_CASE("iOptron goto-safety - a synchronous GOTO whose landing position cannot be read fails and stops the mount",
          "[ioptron][telescope][slewfailure][goto-safety]") {
    // HEM27: no final-approach trim, so the wait goes straight to its position reads.
    alpacacore::test::FakeIoptronMount mount("0025", /*landing_ra_error_arcsec=*/0.0);
    REQUIRE(mount.ok());
    alpacacore::test::FakeTaskClock clock;
    auto driver = safety_driver(mount, clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    const int stops_before = mount.count(":Q#");

    // The poll reads the position too, and three failed polls would latch a fault that Slewing reports before the wait
    // reaches its landing reads. So the poll is paused and ticked by hand: once the 2 s hold is over, one tick samples
    // the stopped mount (Slewing ends), and only then do the position reads start to fail, for the wait's own three
    // direct reads alone. The clock moves only while the call waits on it: a slow call thread would let
    // it pass the paused poll's 30 s staleness bound.
    alpacacore::vendor::ioptron::set_state_poll_paused_for_testing(*driver, true);
    const bool stop_write_fails = GENERATE(false, true);
    alpacacore::test::SendFaultGuard<alpacacore::vendor::ioptron::iOptronProtocolWrapper> fault(
        EHOSTUNREACH, [](const std::string& command) { return command == ":Q#"; });
    if (stop_write_fails) fault.arm();
    bool armed = false;
    std::exception_ptr error;
    std::atomic<bool> done{false};
    std::thread caller([&] {
        try {
            driver->slew_to_coordinates(5.5, 20.0);
        } catch (...) {
            error = std::current_exception();
        }
        done = true;
    });
    const auto finished = [&] { return done.load(); };
    CHECK(alpacacore::test::wait_for_caller(clock, caller.get_id(), finished));
    const auto began = clock.now();  // the wait for the sent GOTO is parked on the clock
    alpacacore::test::step_until(clock, finished,
                                 {.step = std::chrono::milliseconds(500),
                                  .on_thread = caller.get_id(),
                                  .advance = [&](std::chrono::nanoseconds step) {
                                      if (!armed && clock.now() - began >= std::chrono::seconds(6)) {
                                          armed = true;
                                          alpacacore::vendor::ioptron::poll_state_now_for_testing(*driver);
                                          mount.fail_next_position_reads(3);
                                      }
                                      clock.advance(step);
                                  }});
    alpacacore::test::join_or_abort(caller, finished, clock, std::chrono::milliseconds(500));
    int code = 0;
    const std::string message = message_of(error, &code);
    CHECK(code == alpacacore::AlpacaError::DriverException);
    CHECK(contains(message, "the mount position could not be read to confirm the landing"));
    CHECK(contains(message, stop_write_fails ? "the stop could not be sent, so the mount may still be moving"
                                             : "the mount was sent a stop"));
    CHECK(mount.count(":Q#") == stops_before + (stop_write_fails ? 0 : 1));
    CHECK(fault.failed() == (stop_write_fails ? 1 : 0));
    fault.disarm();
    driver->set_connected(false);
}

// Issue #2396: Slewing goes false, but the position keeps moving (over 30 arcsec a poll, so never stable) and never
// comes within 60 arcsec of the target. The GOTO deadline (#2769) of the stability wait, on the task clock, fails the
// slew and sends :Q#.
TEST_CASE("iOptron goto-safety - a synchronous GOTO whose position never settles times out and stops the mount",
          "[ioptron][telescope][slewfailure][goto-safety]") {
    // HEM27: no final-approach trim; the mount lands 3600 arcsec off and drifts further away on every read.
    alpacacore::test::FakeIoptronMount mount("0025", /*landing_ra_error_arcsec=*/3600.0);
    REQUIRE(mount.ok());
    alpacacore::test::FakeTaskClock clock;
    auto driver = safety_driver(mount, clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    mount.set_position_drift_per_read(100.0);
    const int stops_before = mount.count(":Q#");

    const std::exception_ptr error = run_stepping_clock(clock, [&] { driver->slew_to_coordinates(5.5, 20.0); });
    int code = 0;
    const std::string message = message_of(error, &code);
    CHECK(code == alpacacore::AlpacaError::DriverException);
    CHECK(contains(message, "SlewToCoordinates timed out waiting for the mount to land on the target"));
    CHECK(contains(message, "the mount was sent a stop"));
    CHECK(mount.count(":Q#") == stops_before + 1);
    mount.set_position_drift_per_read(0.0);
    driver->set_connected(false);
}
