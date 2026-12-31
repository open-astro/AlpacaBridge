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

#pragma once

// Helpers and a polled-driver rig every driver test file shares: free functions, plus PolledRig;
// a file includes this header instead of keeping its own copy. wait_until is the one real-time predicate wait:
// scripts/check_docs_drift.py check 32 fails a test file that defines its own, under any of its old names.

#include <alpacacore/alpacadriver.h>
#include <alpacacore/focuser_driver.h>
#include <alpacacore/telescope_driver.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/host_clock_trust.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/util/serial_link.h>
#include <alpacacore/util/test_seams.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <exception>
#include <filesystem>
#include <functional>
#include <future>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <utility>
#include <variant>
#include <vector>

#include "catch2_compat.h"
#include "connect_hold_gate.h"  // Latch
#include "fake_task_clock.h"

namespace alpacacore::test {

// Sets TZ for one case and restores it after.
struct TimeZoneGuard {
    explicit TimeZoneGuard(const char* zone) {
        if (const char* old = std::getenv("TZ")) previous = old;
        ::setenv("TZ", zone, 1);
        ::tzset();
    }
    ~TimeZoneGuard() {
        if (previous) {
            ::setenv("TZ", previous->c_str(), 1);
        } else {
            ::unsetenv("TZ");
        }
        ::tzset();
    }
    TimeZoneGuard(const TimeZoneGuard&) = delete;
    TimeZoneGuard& operator=(const TimeZoneGuard&) = delete;
    std::optional<std::string> previous;
};

// Issue #2419: pins whether the host clock is trusted for a mount's own clock (util::HostClockTrust): the kernel
// probe answers `synchronized` and the latch starts clear; both are restored on exit. A case whose mount sets its clock
// from the host at connect holds one, so it does not depend on the runner's NTP state.
struct HostClockTrustGuard {
    explicit HostClockTrustGuard(bool synchronized) {
        util::HostClockTrust::reset_for_testing();
        util::ClientUtcWarning::set_host_synchronized_probe([synchronized] { return synchronized; });
    }
    ~HostClockTrustGuard() {
        util::ClientUtcWarning::set_host_synchronized_probe(nullptr);
        util::HostClockTrust::reset_for_testing();
    }
    HostClockTrustGuard(const HostClockTrustGuard&) = delete;
    HostClockTrustGuard& operator=(const HostClockTrustGuard&) = delete;
};

// Issue #2896: the log sink for its lifetime. Its first `throws` calls throw (a std::runtime_error, or an int, which
// no `catch (const std::exception&)` takes), and every later call records the message. A module that logs inside a
// try (a store reading a malformed file logs a WARN) is driven into its catch through it. Restores the previous sink.
class ThrowingLogSink {
public:
    enum class Kind { StdException, NonStd };
    explicit ThrowingLogSink(Kind kind, int throws = 1) : previous_(logging::get_log_sink()) {
        logging::set_log_sink([this, kind, throws](logging::LogLevel, std::string_view, std::string_view message) {
            const std::lock_guard<std::mutex> lock(mutex_);
            if (thrown_ < throws) {
                ++thrown_;
                if (kind == Kind::StdException) {
                    throw std::runtime_error("log sink failure");
                }
                throw 2896;
            }
            messages_.emplace_back(message);
        });
    }
    ~ThrowingLogSink() { logging::set_log_sink(previous_); }
    ThrowingLogSink(const ThrowingLogSink&) = delete;
    ThrowingLogSink& operator=(const ThrowingLogSink&) = delete;

    int thrown() const {
        const std::lock_guard<std::mutex> lock(mutex_);
        return thrown_;
    }
    std::vector<std::string> messages() const {
        const std::lock_guard<std::mutex> lock(mutex_);
        return messages_;
    }

private:
    logging::LogSink previous_;
    mutable std::mutex mutex_;
    int thrown_ = 0;
    std::vector<std::string> messages_;
};

// Issue #2896: binds a unix socket at @p path and closes it, leaving a file that exists but that no open() can read
// (ENXIO, for root too), so a reader's "present but unreadable" branch runs. Returns false when it could not.
inline bool make_unopenable_file(const std::filesystem::path& path) {
    sockaddr_un addr{};
    addr.sun_family = AF_UNIX;
    const std::string text = path.string();
    if (text.size() >= sizeof(addr.sun_path)) {
        return false;
    }
    std::memcpy(addr.sun_path, text.c_str(), text.size() + 1);
    const int fd = ::socket(AF_UNIX, SOCK_STREAM, 0);
    if (fd < 0) {
        return false;
    }
    const bool bound = ::bind(fd, reinterpret_cast<const sockaddr*>(&addr), sizeof(addr)) == 0;
    ::close(fd);
    return bound;
}

// Declare the latch before the rig and the guard after it. On assertion unwind, the held worker
// can then return before the rig joins it, with the latch alive for the whole join.
struct ReleaseLatchOnExit {
    Latch& latch;
    ~ReleaseLatchOnExit() { latch.release(); }
};

// A thread factory whose bodies wait on `latch` before they run.
inline auto spawn_held_by(Latch& latch) {
    return [&latch](std::function<void()> body) {
        return std::thread([&latch, body = std::move(body)] {
            latch.block();
            body();
        });
    };
}

// serial_link.h's test seam for the write() under SerialLink::write_all(), installed until the scope ends. A pty's
// write() fails only once the far end is gone, so a write error the link survives has no test without it.
class WriteSeam {
public:
    explicit WriteSeam(alpacacore::util::TtyWriteFn fn)
        : saved_(alpacacore::util::tty_write_syscall_for_testing().exchange(fn)) {}
    ~WriteSeam() { alpacacore::util::tty_write_syscall_for_testing().store(saved_); }
    WriteSeam(const WriteSeam&) = delete;
    WriteSeam& operator=(const WriteSeam&) = delete;

private:
    alpacacore::util::TtyWriteFn saved_;
};

// EINVAL is no loss errno (is_serial_loss_errno()): the write fails and the link stays.
inline ssize_t write_einval(int, const void*, std::size_t) {
    errno = EINVAL;
    return -1;
}

// Fails the test case unless fn throws an AlpacaException with expected_code.
// A bare CHECK_THROWS_AS(..., AlpacaException) passes for any code.
inline void require_alpaca_error(const std::function<void()>& fn, int expected_code) {
    try {
        fn();
        FAIL("Expected AlpacaException");
    } catch (const alpacacore::AlpacaException& ex) {
        REQUIRE(ex.error_code() == expected_code);
    }
}

// #4171: exercise both edges of the two-digit year window with and without a connection.
// The caller supplies the instants that start the first valid and first invalid years on the wire.
template <typename Rig, typename WriteCount>
void check_mount_clock_window(Rig& rig, std::chrono::system_clock::time_point first,
                              std::chrono::system_clock::time_point end, WriteCount writes) {
    using namespace std::chrono_literals;
    const auto check_refusals = [&] {
        for (const auto bad : {first - 1ms, end}) {
            require_alpaca_error([&] { rig.driver->set_utc_date(bad); }, AlpacaError::InvalidValue);
        }
    };
    check_refusals();
    rig.connect();
    check_refusals();
    CHECK(writes() == 0);
    rig.driver->set_utc_date(first);
    rig.driver->set_utc_date(end - 1s);
    CHECK(writes() == 2);
}

// The Alpaca error code fn throws, or 0 when it returns (ASCOM "no error"). When message is not null it receives
// the exception's text. A non-Alpaca exception is not caught: on a test thread it fails the case. A call on a
// worker thread, where an escaping exception ends the whole run, is worker_code_of (or sits in a catch-all).
inline int error_code_of(const std::function<void()>& fn, std::string* message = nullptr) {
    try {
        fn();
    } catch (const alpacacore::AlpacaException& ex) {
        if (message != nullptr) *message = ex.what();
        return ex.error_code();
    }
    return 0;
}

// The code and message of the AlpacaException fn throws; {0, ""} when it returns.
inline std::pair<int, std::string> thrown_by(const std::function<void()>& fn) {
    std::string message;
    const int code = error_code_of(fn, &message);
    return {code, message};
}

// Decision 0009 rule 1: a write must report the same latched fault as the third failed status read.
inline std::pair<int, std::string> latch_status_fault(const AlpacaDriver& driver, const std::function<void()>& read) {
    for (int i = 0; i < 2; ++i) {
        require_alpaca_error(read, AlpacaError::DriverException);
    }
    auto error = thrown_by(read);
    REQUIRE(driver.get_connected());
    REQUIRE_FALSE(driver.get_link_fault().empty());
    REQUIRE(error.first == AlpacaError::DriverException);
    REQUIRE(error.second.ends_with(" communications compromised: " + driver.get_link_fault()));
    return error;
}

// error_code_of for a thread other than the test thread, where an escaping exception ends the whole run
// instead of failing one case: a non-Alpaca exception returns -1. Never call it on the test thread.
inline int worker_code_of(const std::function<void()>& fn) {
    try {
        return error_code_of(fn);
    } catch (...) {
        return -1;
    }
}

// The message of the AlpacaException fn throws, after requiring expected_code.
inline std::string alpaca_error_message(const std::function<void()>& fn, int expected_code) {
    try {
        fn();
    } catch (const alpacacore::AlpacaException& ex) {
        REQUIRE(ex.error_code() == expected_code);
        return ex.what();
    }
    FAIL("Expected AlpacaException");
    return {};
}

// True once a Park has ended: the mount is parked, or a read reports the failure.
inline bool park_done(alpacacore::TelescopeDriver& d) {
    try {
        return d.get_at_park() || !d.get_slewing();
    } catch (const alpacacore::AlpacaException&) {
        return true;
    }
}

// Wall-clock time one call takes.
template <typename Fn>
std::chrono::microseconds timed(Fn&& fn) {
    const auto start = std::chrono::steady_clock::now();
    fn();
    return std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::steady_clock::now() - start);
}

// Whether `call` can return within `bound`, a tight real-time limit. A busy host can stop the thread for longer than
// that, and it only ever makes a call slower, so a slow try is repeated, up to five times, and one fast try is enough.
// `call` must meet the same state in each try; `prepare` runs before each one, outside its time. Pass the time the
// fault under test costs as `stall` when a try uses that state up (a held reply that times out): a try that slow fails
// at once.
template <typename Fn>
bool returns_within(std::chrono::nanoseconds bound, Fn&& call, const std::function<void()>& prepare = {},
                    std::chrono::nanoseconds stall = std::chrono::nanoseconds::max()) {
    for (int tries = 0; tries < 5; ++tries) {
        if (prepare) prepare();
        const auto took = timed(call);
        if (took < bound) return true;
        if (took >= stall) return false;
    }
    return false;
}

// Whether one of up to five tries of a check that a busy host can miss is good. `attempt` builds all that it uses (the
// fake, the link, the driver) again each time: what a missed try left behind, such as a late reply, could make the next
// one good although the code under test is wrong.
template <typename Fn>
bool one_good_try(Fn&& attempt) {
    for (int tries = 0; tries < 5; ++tries) {
        if (attempt()) return true;
    }
    return false;
}

// Waits until another thread brings `pred` true: polls it every 1 ms of real time (steady_clock) and once more at
// the deadline. Returns as soon as it holds, so a passing wait never costs the bound; false after `bound`. A case that
// asserts something must NOT happen passes its own short bound. Never use it to wait out a driver timer: that goes
// through the fake clock (decision 0005 rule 2).
template <typename Pred>
bool wait_until(Pred&& pred, std::chrono::milliseconds bound = std::chrono::seconds(20)) {
    const auto deadline = std::chrono::steady_clock::now() + bound;
    while (std::chrono::steady_clock::now() < deadline) {
        if (pred()) return true;
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    return static_cast<bool>(pred());
}

namespace detail {
inline std::atomic<Latch*>& link_loss_gap_latch() {
    static std::atomic<Latch*> latch{nullptr};
    return latch;
}
inline std::atomic<std::thread::id>& link_loss_gap_thread() {
    static std::atomic<std::thread::id> id{};
    return id;
}
// The util::link_loss_recheck_gap_for_testing() hook: holds the helper's worker the first time it gets here. Any
// other thread (a driver's own thread) passes, so the held thread is always one the helper joins.
inline void hold_first_in_link_loss_gap() noexcept {
    if (std::this_thread::get_id() != link_loss_gap_thread().load()) return;
    if (Latch* latch = link_loss_gap_latch().exchange(nullptr)) latch->block();
}
}  // namespace detail

// Holds a getter in util::link_loss_recheck_gap(), where it has read a latched link loss and not yet re-checked it
// under the lock (#3808). Calls `getter` on its own thread until a call reaches the gap (a node check finds a pull only
// once the kernel has removed the node) or 2 s pass. Runs `in_gap` on this thread while that call is held (a
// Disconnect and a Connect), then lets it go and joins the thread, whatever `in_gap` did. Only that thread is held;
// any other thread passes the gap. False when no call reached it. `getter` must not throw.
inline bool hold_in_link_loss_gap(const std::function<void()>& getter, const std::function<void()>& in_gap) {
    Latch latch;
    const auto entered = [&] {
        const std::lock_guard<std::mutex> lock(latch.mutex);
        return latch.entered;
    };
    std::atomic<bool> returned{false};
    detail::link_loss_gap_latch().store(&latch);
    util::link_loss_recheck_gap_for_testing().store(&detail::hold_first_in_link_loss_gap);
    std::thread worker([&] {
        detail::link_loss_gap_thread().store(std::this_thread::get_id());
        (void)wait_until(
            [&] {
                getter();
                return entered();
            },
            std::chrono::seconds(2));
        returned.store(true);
    });
    const bool held = wait_until([&] { return entered() || returned.load(); }) && entered();
    std::exception_ptr failure;
    if (held) {
        try {
            in_gap();
        } catch (...) {
            failure = std::current_exception();
        }
    }
    util::link_loss_recheck_gap_for_testing().store(nullptr);
    detail::link_loss_gap_latch().store(nullptr);
    latch.release();
    worker.join();
    detail::link_loss_gap_thread().store(std::thread::id{});
    if (failure) std::rethrow_exception(failure);
    return held;
}

// Aborts the run when the case that holds it has not ended within `bound` of real time. For a hang no wait in the
// case can bound: a driver thread that deadlocks or loops while it holds the state lock that the case's next getter or
// Disconnect needs, so the test thread itself blocks in a driver call. A mutant that does that fails in `bound`
// instead of at Mull's timeout (#3274). Catch2's SIGABRT handler names the case. Give a bound far above the case's run
// time under load: it never fires on a passing run.
class CaseWatchdog {
public:
    explicit CaseWatchdog(std::chrono::seconds bound)
        : thread_([this, bound] {
              std::unique_lock<std::mutex> lock(mutex_);
              if (!cv_.wait_for(lock, bound, [this] { return ended_; })) {
                  std::fprintf(stderr, "CaseWatchdog: the case ran past its %lld s bound; aborting\n",
                               static_cast<long long>(bound.count()));
                  std::abort();
              }
          }) {}
    CaseWatchdog(const CaseWatchdog&) = delete;
    CaseWatchdog& operator=(const CaseWatchdog&) = delete;
    ~CaseWatchdog() {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            ended_ = true;
        }
        cv_.notify_all();
        thread_.join();
    }

private:
    std::mutex mutex_;
    std::condition_variable cv_;
    bool ended_ = false;
    std::thread thread_;  // last: it starts once the members it reads exist
};

struct StepOptions {
    std::chrono::nanoseconds step = std::chrono::milliseconds(250);
    std::chrono::nanoseconds limit = std::chrono::seconds(60);       // of virtual time
    std::chrono::milliseconds rendezvous = std::chrono::seconds(2);  // of real time, for each step's waits
    std::optional<std::thread::id> on_thread = std::nullopt;         // step while this thread is parked
    // Moves every clock the case models by a step, this one last (it wakes the bodies); null moves only this one.
    std::function<void(std::chrono::nanoseconds)> advance = nullptr;
};

// The one way a case steps virtual time until something observable holds (open-astro#3777). Each step waits for the
// clock to be quiet (FakeTaskClock::wait_for_quiescent()), moves it, and waits for what that woke to park again, so a
// case names no count of the driver's parked threads. `on_thread` replaces the quiet rule with "this thread is
// parked": for a thread the test itself started, which the clock does not know before its first wait, or to step one
// body while another thread stays off the clock on purpose. A case that pins an interleaving uses the clock's own
// rendezvous calls instead.
//
// Returns done(): true as soon as it holds; false after `limit`, or when the clock does not go quiet within
// `rendezvous` and done() has not turned true meanwhile (nothing waits on the clock, or a thread is blocked off it).
inline bool step_until(FakeTaskClock& clock, const std::function<bool()>& done, const StepOptions& options = {}) {
    // Waits for `ready`, or for done(): a thread may block off the clock right where done() holds.
    const auto ready_or_done = [&](const auto& ready) {
        const auto give_up = std::chrono::steady_clock::now() + options.rendezvous;
        constexpr std::chrono::milliseconds kSlice{20};
        while (!ready(kSlice)) {
            if (done()) return true;
            if (std::chrono::steady_clock::now() >= give_up) return false;
        }
        return true;
    };
    const auto parked = [&](std::chrono::milliseconds bound) {
        return options.on_thread ? clock.wait_for_waiter_thread(*options.on_thread, bound)
                                 : clock.wait_for_quiescent(bound);
    };
    const auto settled = [&](std::chrono::milliseconds bound) {
        return options.on_thread ? clock.wait_for_thread_settled(*options.on_thread, bound)
                                 : clock.wait_for_woken_settled(bound);
    };
    for (std::chrono::nanoseconds spent{0}; spent < options.limit; spent += options.step) {
        if (done()) return true;
        if (!ready_or_done(parked) || done()) return done();
        if (options.advance) {
            options.advance(options.step);
        } else {
            clock.advance(options.step);
        }
        if (!ready_or_done(settled)) return done();
    }
    if (!done()) static_cast<void>(ready_or_done(parked));  // what the last step woke may still be on its way to `done`
    return done();
}

/// A thread factory for a driver's spawn seam that counts its bodies: each one from before its thread starts until the
/// body has returned. Install factory() before the connect, as the seam requires. A command in the fake device's log,
/// or a later exchange, does not say that the body which sent it has acted on the reply; ended() does. A case that sets
/// another factory gets no count: ended() is then true at once.
class CountedBodies {
public:
    using Factory = std::function<std::thread(std::function<void()>)>;
    Factory factory() {
        return [this](std::function<void()> body) {
            live_.fetch_add(1);
            try {
                return std::thread([this, body = std::move(body)] {
                    body();
                    live_.fetch_sub(1);
                });
            } catch (...) {
                live_.fetch_sub(1);
                throw;
            }
        };
    }
    int live() const { return live_.load(); }
    [[nodiscard]] bool ended(std::chrono::milliseconds bound = std::chrono::seconds(10)) const {
        return wait_until([this] { return live() == 0; }, bound);
    }
    // True once exactly `count` bodies are live, for a case that holds one body while it waits for another to end.
    [[nodiscard]] bool live_is(int count, std::chrono::milliseconds bound = std::chrono::seconds(10)) const {
        return wait_until([this, count] { return live() == count; }, bound);
    }

private:
    std::atomic<int> live_{0};
};

/// After a link is dropped: steps the clock until the driver's status poll finds the loss and Connected reads false.
/// The poll can end at any point of a step, and then nothing waits on the clock any more: a loop that reads Connected
/// and then waits for the parked poll fails when the poll finds the loss between the two.
inline bool step_until_disconnected(FakeTaskClock& clock, const alpacacore::AlpacaDriver& driver,
                                    std::chrono::nanoseconds step = std::chrono::milliseconds(250)) {
    return step_until(clock, [&] { return !driver.get_connected(); },
                      {.step = step, .limit = std::chrono::seconds(10), .rendezvous = std::chrono::seconds(5)});
}

/// Whether a motion is over: Slewing reads false, or raises the failure the motion ended with. One read tells both:
/// with two (`!error().empty() || !get_slewing()`), a motion that fails between them throws out of the stepping
/// predicate.
inline bool slewing_over(const alpacacore::TelescopeDriver& driver) {
    try {
        return !driver.get_slewing();
    } catch (const alpacacore::AlpacaException&) {
        return true;
    }
}

/// #3907: after a stop, Slewing reads true until the driver's stop check has verified it, then false. Steps the clock
/// until then; a stop that never verifies throws from Slewing.
inline bool slewing_ends_verified(alpacacore::TelescopeDriver& driver, FakeTaskClock& clock) {
    return driver.get_slewing() &&
           step_until(clock, [&] { return !driver.get_slewing(); }, {.limit = std::chrono::seconds(10)});
}

// Waits until `caller`, a thread the test started, is parked on `clock` or `returned()` holds. The clock does not know
// such a thread before its first wait there, so step_until() could otherwise spend its whole limit before a loaded host
// runs the thread at all. Not for a call that first blocks off the clock: that costs `bound`. False when the caller
// neither parked nor returned within `bound`: check it, since stepping on would run time ahead of the caller (#3784).
[[nodiscard]] inline bool wait_for_caller(FakeTaskClock& clock, std::thread::id caller,
                                          const std::function<bool()>& returned,
                                          std::chrono::milliseconds bound = std::chrono::seconds(10)) {
    return wait_until([&] { return returned() || clock.wait_for_waiter_thread(caller, std::chrono::milliseconds(0)); },
                      bound);
}

// std::async() for a blocking driver call that step_until() then steps to its end: returns after wait_for_caller(),
// and fails the case when the call did not reach the clock within `bound`.
template <typename Fn>
auto async_on_clock(FakeTaskClock& clock, Fn fn, std::chrono::milliseconds bound = std::chrono::seconds(10)) {
    auto id = std::make_shared<std::promise<std::thread::id>>();
    auto started = id->get_future();
    auto call = std::async(std::launch::async, [id, fn = std::move(fn)]() mutable {
        id->set_value(std::this_thread::get_id());
        return fn();
    });
    const bool on_clock = wait_for_caller(
        clock, started.get(), [&] { return call.wait_for(std::chrono::seconds(0)) == std::future_status::ready; },
        bound);
    if (!on_clock) FAIL_CHECK("async_on_clock: the call neither waited on the clock nor returned");
    return call;
}

// std::async() for a call a case times: returns once its thread runs, so a wait_for() after it measures the call and
// not the time a loaded host takes to start the thread.
template <typename Fn>
auto async_running(Fn fn) {
    auto entered = std::make_shared<std::promise<void>>();
    auto running = entered->get_future();
    auto call = std::async(std::launch::async, [entered, fn = std::move(fn)]() mutable {
        entered->set_value();
        return fn();
    });
    running.wait();
    return call;
}

// Joins `worker` once `done()` holds, stepping `clock` by `step` for up to `grace` of real time so a late worker
// still gets its wakes. A worker that has not returned by then is stuck (a deadlock a mutant made, say): the case
// fails and the binary aborts, since the thread holds the case's fixtures and can be neither joined nor abandoned
// (as drain_cgx_clock_task does). A run that would hang until Mull's timeout fails in seconds instead (#3274).
inline void join_or_abort(std::thread& worker, const std::function<bool()>& done, FakeTaskClock& clock,
                          std::chrono::nanoseconds step, std::chrono::milliseconds grace = std::chrono::seconds(10)) {
    if (!clock.drain_until(done, step, grace)) {
        FAIL_CHECK("a worker thread did not return; aborting instead of hanging in join()");
        std::abort();
    }
    worker.join();
}

// Finish a call already in flight. Ignore waiters that predate it (for example, a paused status poll).
// Keep stepping on a timeout so the caller can unwind before its thread is joined and the case fails.
// Each step waits up to `settle` for what it woke to park again, then calls `on_step`, if any.
inline void join_stepping(FakeTaskClock& clock, std::thread& caller, const std::atomic<bool>& done,
                          std::uint64_t wait_snapshot, std::chrono::nanoseconds step,
                          std::chrono::milliseconds settle = std::chrono::milliseconds(100),
                          const std::function<void()>& on_step = {}) {
    using std::chrono::milliseconds;
    const auto caller_id = caller.get_id();
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(60);
    while (!done.load() && std::chrono::steady_clock::now() < deadline) {
        bool parked = clock.wait_for_waiter_thread(caller_id, milliseconds(20));
        if (!parked) {
            parked = clock.has_new_waiter_since(wait_snapshot);
        }
        if (parked && !done.load()) {
            clock.advance(step);
            static_cast<void>(clock.wait_for_woken_settled(settle));
            if (on_step) on_step();
        }
    }
    const bool returned = done.load();
    while (!done.load()) {
        clock.advance(std::chrono::hours(1));
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    caller.join();
    REQUIRE(returned);
}

// Runs `fn`, a call that waits on `clock` (a verified AbortSlew, #2412), on its own thread and steps the clock by
// `step` until it returns, then rethrows what it threw. Each step waits for the caller to park or for a parked
// worker whose first wait was registered after the snapshot. A known worker between waits cannot drive the clock
// when it parks again (#3046), so a slow reply cannot age a paused poll's frame past util::kLinkStalenessBound
// (#2685). The loop polls `done` every 20 ms. If the call is still running after 60 s, the helper releases and
// joins it before failing the case.
template <typename Fn>
void call_stepping(FakeTaskClock& clock, Fn&& fn, std::chrono::nanoseconds step = std::chrono::milliseconds(50)) {
    std::exception_ptr error;
    std::atomic<bool> done{false};
    const auto wait_snapshot = clock.waiter_snapshot();
    std::thread caller([&] {
        try {
            fn();
        } catch (...) {
            error = std::current_exception();
        }
        done.store(true);
    });
    join_stepping(clock, caller, done, wait_snapshot, step);
    if (error) std::rethrow_exception(error);
}

// Runs `call`, a synchronous slew that waits on `clock`, on its own thread and steps the clock by 500 ms until it
// returns. Returns what it threw, or null. A step waits for `call` to park, as call_stepping()'s does: a step taken
// before that passes virtual time the slew's deadline does not count. Each step lets a poll finish its tick, and
// `on_step` (if any) sees the virtual time stepped so far; it must not throw.
inline std::exception_ptr run_stepping_clock(FakeTaskClock& clock, const std::function<void()>& call,
                                             const std::function<void(std::chrono::nanoseconds)>& on_step = {}) {
    // The connect's own tasks (the poll) reach their first wait before the snapshot, so they cannot pass for workers
    // of `call`.
    static_cast<void>(clock.wait_for_quiescent(std::chrono::seconds(5)));
    const auto began = clock.now();
    const auto wait_snapshot = clock.waiter_snapshot();
    std::exception_ptr error;
    std::atomic<bool> done{false};
    std::thread caller([&] {
        try {
            call();
        } catch (...) {
            error = std::current_exception();
        }
        done.store(true);
    });
    join_stepping(clock, caller, done, wait_snapshot, std::chrono::milliseconds(500), std::chrono::seconds(5), [&] {
        if (on_step) on_step(clock.now() - began);
    });
    return error;
}

// AbortSlew returns once its stops are sent and verifies them on the slew slot (#3202): steps the clock until
// Slewing reads false, or rethrows what AbortSlew or Slewing threw.
inline void abort_slew_stepping(FakeTaskClock& clock, alpacacore::TelescopeDriver& driver) {
    call_stepping(clock, [&] {
        driver.abort_slew();
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(30);
        while (driver.get_slewing()) {
            if (std::chrono::steady_clock::now() > deadline) {
                throw std::runtime_error("abort_slew_stepping: Slewing still true 30 s after AbortSlew");
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    });
}

// A stop check can start on a poll or watchdog thread. Keep its identity and completion flag alive
// with the slot's spawn hook even if an assertion unwinds the test before the driver is destroyed.
struct MotionWorker {
    struct State {
        std::atomic<std::thread::id> id{};
        std::atomic<bool> exited{false};
    };
    std::shared_ptr<State> state = std::make_shared<State>();

    auto spawn() const {
        return [state = state](std::function<void()> body) {
            state->exited = false;
            std::thread thread([state, body = std::move(body)] {
                body();
                state->exited = true;
            });
            state->id = thread.get_id();
            return thread;
        };
    }

    // Every spawn shares `id` and `exited`: a later spawn overwrites them, and a superseded body that exits after it
    // sets `exited` for the newer one, so read `exited` only once the older body is reaped. parked() waits for the
    // newest spawn, so call it when the spawn you mean is that one: it ran synchronously in AsyncOperation::start on
    // this thread, or the case reset `id` first. Otherwise it can read an earlier, exited body's id and time out.
    bool parked(FakeTaskClock& clock) const {
        using namespace std::chrono_literals;
        return wait_until([&] { return state->id.load() != std::thread::id{}; }, 5s) &&
               clock.wait_for_waiter_thread(state->id.load(), 5s);
    }
};

// Once the stop check is parked, each tick wakes it and waits for it to park again or exit. The poll
// and watchdog also use this clock, so a change in the total wait count cannot identify the check (#3617).
inline bool advance_verify_until(FakeTaskClock& clock, const std::function<bool()>& done,
                                 std::chrono::milliseconds limit = std::chrono::seconds(8)) {
    for (auto spent = std::chrono::milliseconds(0); spent < limit; spent += std::chrono::milliseconds(250)) {
        if (done()) return true;
        clock.advance(std::chrono::milliseconds(250));
        if (!clock.wait_for_woken_settled(std::chrono::seconds(5))) return false;
    }
    return done();
}

inline void advance_verify_for(FakeTaskClock& clock, std::chrono::seconds total) {
    const auto end = clock.now() + total;
    REQUIRE(advance_verify_until(clock, [&] { return clock.now() >= end; }, total));
}

// Advances the fake clock one poll period, then waits (up to `bound` of real time) until the woken poll
// body is parked on the clock again. Fails the test case when it does not settle or park.
inline void tick(FakeTaskClock& clock, std::chrono::nanoseconds period, std::chrono::milliseconds bound) {
    clock.advance(period);
    REQUIRE(clock.wait_for_woken_settled(bound));
    REQUIRE(clock.wait_for_waiters(1, bound));
}

// A driver's poll thread may not have parked on the clock yet when a case advances it right after the connect, and an
// advance that lands before the thread registers its wait is lost to it (its first tick is then a period after the
// later time). So the first advance waits, up to a second of real time, for any waiter to be there. Only a driver whose
// poll has ended (a lost link) pays the second, and nothing is lost by it.
inline void wait_for_a_parked_waiter(FakeTaskClock& clock) {
    static_cast<void>(clock.wait_for_waiters(1, std::chrono::seconds(1)));
}

// Ages the clock past a driver's 30 s post-connect grace (31 s after `connected_at`, the clock's current time by
// default) in steps of at most 5 s, waiting after each for what it woke to park again: a driver with a poll samples at
// each step, so no getter reads a frame older than util::kLinkStalenessBound, which one 31 s jump would leave it.
inline void age_past_connect_grace(FakeTaskClock& clock, FakeTaskClock::clock::time_point connected_at,
                                   std::chrono::milliseconds bound = std::chrono::seconds(5)) {
    constexpr auto kStep = std::chrono::seconds(5);
    const auto target = connected_at + std::chrono::seconds(31);
    wait_for_a_parked_waiter(clock);
    while (clock.now() < target) {
        clock.advance(std::min<std::chrono::nanoseconds>(kStep, target - clock.now()));
        static_cast<void>(clock.wait_for_woken_settled(bound));
    }
}

inline void age_past_connect_grace(FakeTaskClock& clock) { age_past_connect_grace(clock, clock.now()); }

// A connected iOptron telescope parks two tasks on its clock: the state poll and the clock-sync body.
// wait_for_a_parked_waiter() returns on the first, so a step taken before the poll has parked is lost to it, and its
// connect frame then ages past util::kLinkStalenessBound (a getter reads "link lost"). Call it after the connect and
// before the first step.
inline constexpr std::size_t kIoptronConnectWaiters = 2;
inline void wait_for_ioptron_connect_parked(FakeTaskClock& clock,
                                            std::chrono::milliseconds bound = std::chrono::seconds(5)) {
    REQUIRE(clock.wait_for_waiters(kIoptronConnectWaiters, bound));
}

// Advances the clock by `d` in steps of at most 5 s, waiting after each for what it woke to park again: a driver with
// a poll samples at each step, so a getter that reads afterwards serves a frame measured at the end of `d`, and none
// is older than util::kLinkStalenessBound (one long jump would leave it so). Each step of 250 ms or more is one poll
// cycle (the poll sleeps one period per wake and skips the ticks a step spans, with no catch-up).
inline void advance_polling(FakeTaskClock& clock, std::chrono::nanoseconds d,
                            std::chrono::milliseconds bound = std::chrono::seconds(5)) {
    constexpr auto kStep = std::chrono::seconds(5);
    const auto target = clock.now() + d;
    wait_for_a_parked_waiter(clock);
    while (clock.now() < target) {
        clock.advance(std::min<std::chrono::nanoseconds>(kStep, target - clock.now()));
        static_cast<void>(clock.wait_for_woken_settled(bound));
    }
}

// Connects the driver, then waits (up to `bound` of real time) for its poll body, and the `waiters` - 1 other tasks its
// connect starts on the clock, to park. Returns whether they parked; a caller that must fail on a missed rendezvous
// wraps the call in REQUIRE.
inline bool connect_and_park(alpacacore::AlpacaDriver& driver, FakeTaskClock& clock, std::chrono::milliseconds bound,
                             std::size_t waiters = 1) {
    driver.set_connected(true);
    return clock.wait_for_waiters(waiters, bound);
}

// The poll period and the real-time bound a PolledRig ticks and parks with.
struct RigTiming {
    std::chrono::nanoseconds period;
    std::chrono::milliseconds bound;
    std::size_t waiters = 1;  // the tasks a connect parks on the clock (kIoptronConnectWaiters for iOptron)
};

// A fake clock, a fake and the driver under test, built in that order and destroyed in reverse (the driver goes
// first). A thin wrapper over connect_and_park(), tick() and require_alpaca_error(): it adds no rendezvous logic.
// The factory builds the driver without connecting it, so a case can set up the fake before connect().
// pause() and poll_now() forward to the driver's own poll seams, which a rig of a driver that has them passes in; a
// call to one the rig was not given fails the test case.
template <typename Fake, typename Driver>
class PolledRig {
public:
    using Factory = std::function<std::unique_ptr<Driver>(Fake&, FakeTaskClock&)>;
    using PauseSeam = std::function<void(Driver&, bool)>;
    using PollNowSeam = std::function<void(Driver&)>;

    PolledRig(RigTiming timing, Factory make, PauseSeam pause = {}, PollNowSeam poll_now = {})
        : timing_(timing), pause_(std::move(pause)), poll_now_(std::move(poll_now)), driver_(make(fake_, clock_)) {}

    PolledRig(const PolledRig&) = delete;
    PolledRig& operator=(const PolledRig&) = delete;

    ~PolledRig() {
        try {
            if (driver_ && driver_->get_connected()) driver_->set_connected(false);
        } catch (...) {  // a destructor must not throw
        }
    }

    // connect_and_park(): whether the poll body parked on the clock. REQUIRE(rig.connect()) to fail on a miss.
    bool connect() { return connect_and_park(*driver_, clock_, timing_.bound, timing_.waiters); }

    void tick(int n = 1) {
        for (int i = 0; i < n; ++i) alpacacore::test::tick(clock_, timing_.period, timing_.bound);
    }

    // Advances the clock by `step`, then waits until the woken poll body settles. Unlike tick() it does not require
    // the poll to park again: a lost link ends it (PolledState::lose_link(), decision 0009 rule 2a).
    void settle_tick(std::chrono::nanoseconds step) {
        clock_.advance(step);
        REQUIRE(clock_.wait_for_woken_settled(timing_.bound));
    }

    // True once the poll body has ended (no waiter left on the clock), within a second of real time.
    bool poll_ended() {
        return wait_until([this] { return clock_.waiter_count() == 0; }, std::chrono::seconds(1));
    }

    // The pause seam: a paused poll skips its cycles but keeps waiting on the clock.
    void pause(bool on) {
        if (!pause_) FAIL("PolledRig: no pause seam");
        pause_(*driver_, on);
    }
    // The poll-now seam: one poll cycle on the calling thread.
    void poll_now() {
        if (!poll_now_) FAIL("PolledRig: no poll_now seam");
        poll_now_(*driver_);
    }

    void expect_error(int code, const std::function<void()>& fn) { require_alpaca_error(fn, code); }

    Fake& fake() { return fake_; }
    FakeTaskClock& clock() { return clock_; }
    Driver& driver() { return *driver_; }

private:
    RigTiming timing_;
    PauseSeam pause_;
    PollNowSeam poll_now_;
    FakeTaskClock clock_;
    Fake fake_;
    std::unique_ptr<Driver> driver_;
};

// A by-id style symlink a serial driver is configured with, so a replugged device (a new pty fake on a new pty)
// comes back under the same name, as a by-id path does. The driver never holds the raw /dev/pts/N, which devpts
// reissues once freed. Works with any fake that has slave_path().
struct ReplugPort {
    std::filesystem::path path;
    template <typename Fake>
    explicit ReplugPort(const Fake& fake) {
        static std::atomic<int> serial{0};
        path = std::filesystem::temp_directory_path() /
               ("alpacacore-replug-" + std::to_string(::getpid()) + "-" + std::to_string(serial.fetch_add(1)));
        std::filesystem::create_symlink(fake.slave_path(), path);
    }
    template <typename Fake>
    void replug(const Fake& fake) {
        std::filesystem::remove(path);
        std::filesystem::create_symlink(fake.slave_path(), path);
    }
    ~ReplugPort() {
        std::error_code ec;
        std::filesystem::remove(path, ec);
    }
    ReplugPort(const ReplugPort&) = delete;
    ReplugPort& operator=(const ReplugPort&) = delete;
};

// "2026-10-10T21:46:30.626Z" -> system_clock time point. Fails the test case on any other shape.
inline std::chrono::system_clock::time_point parse_timestamp(const std::string& text) {
    int y = 0, mo = 0, d = 0, h = 0, mi = 0, s = 0, ms = 0;
    REQUIRE(std::sscanf(text.c_str(), "%d-%d-%dT%d:%d:%d.%dZ", &y, &mo, &d, &h, &mi, &s, &ms) == 7);
    std::tm tm{};
    tm.tm_year = y - 1900;
    tm.tm_mon = mo - 1;
    tm.tm_mday = d;
    tm.tm_hour = h;
    tm.tm_min = mi;
    tm.tm_sec = s;
    return std::chrono::system_clock::from_time_t(timegm(&tm)) + std::chrono::milliseconds(ms);
}

// The "TimeStamp" entry of a DeviceState list, empty when there is none.
inline std::string time_stamp_of(const std::vector<alpacacore::DeviceState>& state) {
    for (const auto& entry : state) {
        if (entry.name == "TimeStamp") return std::get<std::string>(entry.value);
    }
    return {};
}

/// The names in the driver's DeviceState, in order.
inline std::vector<std::string> device_state_names(const alpacacore::AlpacaDriver& driver) {
    std::vector<std::string> names;
    for (const auto& entry : driver.get_device_state()) names.push_back(entry.name);
    return names;
}

inline std::string time_stamp_of(const alpacacore::AlpacaDriver& driver) {
    return time_stamp_of(driver.get_device_state());
}

/// A log sink for one case: @p on_message sees every message at @p level and above, on the thread that logs it, and
/// may block or throw there (a test seam to hold a thread at a log line). The sink and level in force before are
/// restored when the case ends, however it ends.
class CaseLogSink {
public:
    CaseLogSink(alpacacore::logging::LogLevel level,
                std::function<void(alpacacore::logging::LogLevel, std::string_view)> on_message)
        : previous_sink_(alpacacore::logging::get_log_sink()), previous_level_(alpacacore::logging::get_log_level()) {
        alpacacore::logging::set_log_level(level);
        alpacacore::logging::set_log_sink([fn = std::move(on_message)](alpacacore::logging::LogLevel l,
                                                                       std::string_view,
                                                                       std::string_view m) { fn(l, m); });
    }
    /// As above, and @p on_tagged also sees each message's tag (the component it is logged under).
    CaseLogSink(alpacacore::logging::LogLevel level, alpacacore::logging::LogSink on_tagged)
        : previous_sink_(alpacacore::logging::get_log_sink()), previous_level_(alpacacore::logging::get_log_level()) {
        alpacacore::logging::set_log_level(level);
        alpacacore::logging::set_log_sink(std::move(on_tagged));
    }
    ~CaseLogSink() {
        alpacacore::logging::set_log_sink(previous_sink_);
        alpacacore::logging::set_log_level(previous_level_);
    }
    CaseLogSink(const CaseLogSink&) = delete;
    CaseLogSink& operator=(const CaseLogSink&) = delete;

private:
    alpacacore::logging::LogSink previous_sink_;
    alpacacore::logging::LogLevel previous_level_;
};

// Record a case's log messages, optionally restricted to one component.
class CaseLog {
public:
    explicit CaseLog(std::string component = {})
        : sink_(logging::LogLevel::Debug, [state = state_, component = std::move(component)](
                                              logging::LogLevel level, std::string_view tag, std::string_view message) {
              if (!component.empty() && tag != component) return;
              std::lock_guard<std::mutex> lock(state->mutex);
              state->lines.emplace_back(level, message);
          }) {}

    int count(std::string_view text, std::optional<logging::LogLevel> level = {}) const {
        std::lock_guard<std::mutex> lock(state_->mutex);
        return static_cast<int>(std::count_if(state_->lines.begin(), state_->lines.end(), [&](const auto& line) {
            return (!level || line.first == *level) && line.second.find(text) != std::string::npos;
        }));
    }

    std::vector<std::string> lines(std::string_view prefix) const {
        std::lock_guard<std::mutex> lock(state_->mutex);
        std::vector<std::string> out;
        for (const auto& line : state_->lines) {
            if (line.second.starts_with(prefix)) out.push_back(line.second);
        }
        return out;
    }

private:
    // A worker can still hold a copy of the sink after the case restores the previous one.
    struct State {
        std::mutex mutex;
        std::vector<std::pair<logging::LogLevel, std::string>> lines;
    };
    std::shared_ptr<State> state_ = std::make_shared<State>();
    CaseLogSink sink_;
};

/// Sends a Disconnect while a Connect task is held before it touches the driver, then lets the task run to its end:
/// the Connect finds the newer Disconnect recorded against it and stands down, with no call to the device. `step` runs
/// at each poll of that end: a driver whose teardown waits on a fake clock advances it there.
template <class Driver>
void disconnect_overtakes_connect(Driver& driver, const std::function<void()>& step = [] {}) {
    Latch held;
    std::atomic<bool> stood_down{false};
    {
        CaseLogSink sink(logging::LogLevel::Trace, [&](logging::LogLevel, std::string_view message) {
            if (message == "run_connection_task: entry connect=true") held.block();
            if (message == "consume_pending_disconnect: connect dropped") stood_down.store(true);
        });
        driver.connect();
        REQUIRE(held.wait_entered());
        driver.disconnect();
        held.release();
        REQUIRE(wait_until([&] {
            step();
            return !driver.get_connecting();
        }));
    }
    CHECK(stood_down.load());
    CHECK_FALSE(driver.get_connected());
}

// While it lives, the first `times` serial writes that contain `text` fail with EINVAL, which is not the loss of the
// port: the command never goes out and the link stays up. One at a time.
class RefusedWrite {
public:
    explicit RefusedWrite(std::string text, int times = std::numeric_limits<int>::max()) {
        text_ = std::move(text);
        left_ = times;
        previous_ = util::tty_write_syscall_for_testing().exchange(&write);
    }
    ~RefusedWrite() { util::tty_write_syscall_for_testing().store(previous_); }
    RefusedWrite(const RefusedWrite&) = delete;
    RefusedWrite& operator=(const RefusedWrite&) = delete;

private:
    static ssize_t write(int fd, const void* data, std::size_t size) {
        if (std::string_view(static_cast<const char*>(data), size).find(text_) != std::string_view::npos && left_ > 0) {
            --left_;
            errno = EINVAL;
            return -1;
        }
        return ::write(fd, data, size);
    }

    static inline std::string text_;
    static inline std::atomic<int> left_{0};
    util::TtyWriteFn previous_ = nullptr;
};

// Halts `driver` and starts a Move to `target` between the stop on the wire and the Halt's write of the driver state
// (`halt_sent`, the driver's seam). The Move must wait for the Halt: one that went out there would have its IsMoving
// true overwritten by the Halt's false while the motor runs (#3922). Returns when both have ended.
inline void move_during_halt(alpacacore::FocuserDriver& driver, util::TestHook<void()>& halt_sent, int target) {
    std::future<void> move;
    halt_sent.set([&] {
        move = std::async(std::launch::async, [&] { driver.move(target); });
        CHECK(move.wait_for(std::chrono::milliseconds(200)) == std::future_status::timeout);
    });
    driver.halt();
    halt_sent.set({});
    REQUIRE(move.valid());
    move.get();
}

}  // namespace alpacacore::test
