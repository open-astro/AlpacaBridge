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

#include <alpacacore/util/task_clock.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <set>
#include <stdexcept>
#include <thread>
#include <vector>

namespace alpacacore::test {

/**
 * Virtual-time TaskClock for driver wait tests (issue #697, decision record
 * docs/decisions/0005-task-clock.md). A helper fake, not a driver's connect
 * path: it is listed in HELPER_FAKES in scripts/check_docs_drift.py.
 *
 * Virtual time starts at clock::time_point{} and moves only through
 * advance(). A test starts the code under test, rendezvous with it through
 * wait_for_waiters(n, bound), then advance()s instead of sleeping.
 *
 * The thread that calls advance() must hold no lock of the code under test
 * (decision 0005): advance() takes each due waiter's mutex.
 *
 * Lifetime: the caller's mutex and condition variable passed to wait_for()
 * must outlive any advance() running concurrently with that wait, since
 * advance() may lock and notify them just after the wait returned. The
 * test thread that calls advance() also owns the code under test, so this
 * holds whenever it destroys that code only after advance() returns.
 */
class FakeTaskClock final : public util::TaskClock {
public:
    /// Test-only hook, null by default, the same shape as
    /// FakeQHYSDK::before_call. Called inside wait_for() after the predicate
    /// and deadline checks and before each block, with the caller's mutex
    /// held, and passed the caller's predicate so a hook can hold the waiter
    /// in that window until the predicate turns true. Four cases use it: the
    /// lost-wakeup case in test_task_clock.cpp, the SkyWatcher case "a
    /// reaper's cancel is not lost between a parked task's check and its
    /// block (#743)", and the Celestron and SynScan cases of the same name
    /// in their async_slew_failure suites, each on a clock a connected
    /// driver and a fake mount share.
    using BeforeBlock = std::function<void(const std::function<bool()>& pred)>;

    FakeTaskClock() = default;
    FakeTaskClock(const FakeTaskClock&) = delete;
    FakeTaskClock& operator=(const FakeTaskClock&) = delete;
    ~FakeTaskClock() = default;

    /// Sets the before_block hook, or clears it with nullptr. The hook is
    /// stored and read under the fake's mutex, so it may be set while other
    /// threads are inside wait_for(): a thread already past its hook check
    /// does not call a hook set later. A call in progress runs on its own
    /// copy, so clearing the hook does not wait for it: what the hook
    /// captures must outlive every call, so clear it (and destroy those
    /// captures) only once no thread can still be inside wait_for() on this
    /// clock, for a driver after it is destroyed.
    void set_before_block(BeforeBlock hook) {
        auto stored = hook ? std::make_shared<const BeforeBlock>(std::move(hook)) : nullptr;
        std::lock_guard<std::mutex> guard(mutex_);
        before_block_ = std::move(stored);
    }

    /// Test-only hook, null by default: called inside wait_for() each time the
    /// caller's cv.wait returns, with the caller's lock held, before the
    /// predicate is checked again. A hook may unlock and relock it to stand in
    /// for a woken thread that is not scheduled for a while (open-astro#3071).
    using AfterWake = std::function<void(std::unique_lock<std::mutex>& lock, const std::function<bool()>& pred)>;

    /// Sets the after_wake hook, or clears it with nullptr; the lifetime rule
    /// is set_before_block()'s.
    void set_after_wake(AfterWake hook) {
        auto stored = hook ? std::make_shared<const AfterWake>(std::move(hook)) : nullptr;
        std::lock_guard<std::mutex> guard(mutex_);
        after_wake_ = std::move(stored);
    }

    /// Test-only hook, null by default: called at the start of each
    /// sleep_for(), on the sleeping thread, before the fake's mutex is taken.
    /// The SkyWatcher cases on a lock refused after a stop-wait (#2889) fill
    /// that thread's lock table from it. The same lifetime rule as
    /// set_before_block(): clear it once no thread can still be sleeping.
    void set_before_sleep(std::function<void()> hook) {
        auto stored = hook ? std::make_shared<const std::function<void()>>(std::move(hook)) : nullptr;
        std::lock_guard<std::mutex> guard(mutex_);
        before_sleep_ = std::move(stored);
    }

    /// Test-only hook, null by default: called at the start of each now(), on the calling thread, before the fake's
    /// mutex is taken. It holds a driver's thread at a clock read, or acts there (the GIOTTO command a Disconnect
    /// overtakes). The same lifetime rule as set_before_block().
    void set_before_now(std::function<void()> hook) {
        auto stored = hook ? std::make_shared<const std::function<void()>>(std::move(hook)) : nullptr;
        std::lock_guard<std::mutex> guard(mutex_);
        before_now_ = std::move(stored);
    }

    /// Off by default. On, a sleep_for() does not block: the sleeping thread advance()s the clock by the duration
    /// itself. For a driver whose sleeps pace a fake device that keeps its own time on this clock (the SVBONY SV241
    /// Connect's boot and warm-up retries), so the test needs no thread to step each sleep. The sleeping thread then
    /// takes the due waiters' mutexes, so it must not hold a mutex a due waiter waits with (decision 0005).
    void set_sleeps_advance(bool on) { sleeps_advance_.store(on); }

    /// Off by default. On, a body util::AsyncOperation starts counts as woken until it first waits on this clock or
    /// returns, so wait_for_woken_settled() also waits for it: an advance() cannot run ahead of a body that is still
    /// on its first exchanges, whose deadlines would then start late (the shared mount scenarios, #3555). So does a
    /// body whose wait another thread ends, until its next wait: a state poll held off the line is on its exchange
    /// then, and a clock that runs past the staleness bound meanwhile loses a healthy link (#3909). A body that first
    /// blocks on something other than this clock keeps wait_for_woken_settled() false until its bound.
    void set_track_task_starts(bool on) { track_task_starts_.store(on); }

    /// Off by default. On, a thread whose wait_for() ended by a notify, not by an advance(), counts as woken too, until
    /// its next wait here or its exit. For a driver whose poll waits on this clock for its turn at the link: without
    /// it, a stepping test runs its mount-time budget out while the notified poll is still in its reads.
    void set_track_notified_waits(bool on) { track_notified_waits_.store(on); }

    /// For a spawn seam that drops the body it is given (a held state poll): the thread runs nothing, and
    /// wait_for_quiescent() does not wait for it to reach this clock.
    std::thread spawn_without_body() {
        std::lock_guard<std::mutex> guard(mutex_);
        std::thread thread([] {});
        bodyless_.insert(thread.get_id());
        return thread;
    }

    void task_started(std::thread::id thread) override {
        std::lock_guard<std::mutex> guard(mutex_);
        if (bodyless_.erase(thread) != 0) return;
        task_starts_.push_back(thread);
        count_cv_.notify_all();
        {
            std::lock_guard<std::mutex> tracked(tracker_->mutex);
            tracker_->started.insert(thread);
            tracker_->bodies.insert(thread);
        }
        if (!track_task_starts_.load()) return;
        note_woken(thread);
    }

    void task_returned() override {
        // A body that never waited here is hooked now, so wait_for_quiescent() sees its thread until that exits.
        hook_exit();
        std::lock_guard<std::mutex> guard(tracker_->mutex);
        tracker_->bodies.erase(std::this_thread::get_id());
        // Untracked, a woken body settles only at its next wait or thread exit: a test's spawn hook may run more on
        // the thread after the body.
        if (!track_task_starts_.load()) return;
        if (tracker_->woken.erase(std::this_thread::get_id()) != 0) tracker_->cv.notify_all();
    }

    /// The virtual time. Each call is counted (now_calls()) under the same
    /// lock that reads the time, so a call counted after an advance() has
    /// returned saw the advanced time.
    clock::time_point now() const override {
        std::shared_ptr<const std::function<void()>> before_now;
        {
            std::lock_guard<std::mutex> guard(mutex_);
            before_now = before_now_;
        }
        if (before_now) (*before_now)();
        std::lock_guard<std::mutex> guard(mutex_);
        ++now_calls_;
        count_cv_.notify_all();
        return now_;
    }

    /// The number of now() calls so far.
    std::uint64_t now_calls() const {
        std::lock_guard<std::mutex> guard(mutex_);
        return now_calls_;
    }

    /// The number of waits (wait_for and sleep_for) registered so far, in
    /// total: a count that only grows, unlike waiter_count(). It cannot tell
    /// a woken task that exited from one still between two waits; a test
    /// that must not advance() past the latter uses wait_for_woken_settled()
    /// (open-astro#743).
    std::uint64_t wait_count() const {
        std::lock_guard<std::mutex> guard(mutex_);
        return wait_count_;
    }

    /// Blocks the test thread until wait_count() reaches `n`, or until
    /// `real_timeout` of real time passes; returns whether `n` was reached.
    bool wait_for_wait_count(std::uint64_t n, std::chrono::milliseconds real_timeout) {
        std::unique_lock<std::mutex> guard(mutex_);
        return count_cv_.wait_for(guard, real_timeout, [this, n] { return wait_count_ >= n; });
    }

    /// Blocks the test thread until now() has been called at least `n` times
    /// in total, or until `real_timeout` of real time passes; returns whether
    /// `n` was reached. A driver loop that reads the clock once per pass is
    /// observed through this: take now_calls() after an advance() and wait
    /// for one more to know the loop has run once on the advanced time.
    bool wait_for_now_calls(std::uint64_t n, std::chrono::milliseconds real_timeout) {
        std::unique_lock<std::mutex> guard(mutex_);
        return count_cv_.wait_for(guard, real_timeout, [this, n] { return now_calls_ >= n; });
    }

    /**
     * If pred() is true, return true without registering. Otherwise register
     * a waiter {deadline = now() + timeout, the caller's mutex, &cv} while
     * the caller's mutex is held, and block on the caller's cv (a real
     * cv.wait, no real-time timeout) until pred() is true or the virtual
     * time has reached the deadline; then unregister, still under the
     * caller's mutex, and return pred(). A timeout of zero or less evaluates
     * pred() once and returns without registering.
     */
    bool wait_for(std::unique_lock<std::mutex>& lock, std::condition_variable& cv, std::chrono::nanoseconds timeout,
                  const std::function<bool()>& pred) override {
        if (pred()) {
            return true;
        }
        if (timeout <= std::chrono::nanoseconds::zero()) {
            return false;
        }
        // Lock order: the caller's mutex (held), then the fake's mutex_.
        std::uint64_t id = 0;
        clock::time_point deadline;
        {
            std::lock_guard<std::mutex> guard(mutex_);
            deadline = saturating_deadline(timeout);
            id = next_id_++;
            waiters_.emplace(
                id, Entry{deadline, lock.mutex(), &cv, std::this_thread::get_id(), note_registered(id), &pred});
            ++wait_count_;
            count_cv_.notify_all();
        }
        // The deadline is not checked before the first block. It can only be
        // reached by then through an advance() that ran after the
        // registration above, and that advance() listed this entry and
        // notifies it under the caller's mutex, which is held until cv.wait
        // releases it: the waiter blocks, is notified and counted. Leaving
        // at once instead made advance() find the entry gone and report it
        // as not notified, so a test that rendezvoused through
        // wait_for_waiters() and then counted advance()'s wakes raced the
        // waiter's way from registration to its block (open-astro#743).
        bool blocked = false;
        while (!pred() && !(blocked && reached(deadline))) {
            if (const auto hook = hook_copy()) {
                (*hook)(pred);
            }
            // Nothing can fall between the checks above and this block:
            // advance() notifies a wait_for waiter only while holding the
            // caller's mutex, which is held from the checks until cv.wait
            // releases it.
            cv.wait(lock);
            blocked = true;
            if (const auto wake = wake_hook_copy()) {
                (*wake)(lock, pred);
            }
        }
        {
            // Removed under the caller's mutex (still held) before return, so
            // advance(), which re-checks registration under that mutex, never
            // touches the entry after this wait has returned.
            std::lock_guard<std::mutex> guard(mutex_);
            waiters_.erase(id);
            if (track_notified_waits_.load()) note_woken(std::this_thread::get_id());
        }
        const bool met = pred();
        // Woken by another thread, not by advance(): the body has work to do before the next step.
        if (met && track_task_starts_.load()) note_body_woken(std::this_thread::get_id());
        return met;
    }

    /// Blocks until the virtual time reaches now() + duration, on the fake's
    /// own mutex and condition variable. It counts as a waiter.
    void sleep_for(std::chrono::nanoseconds duration) override {
        std::shared_ptr<const std::function<void()>> before_sleep;
        {
            std::lock_guard<std::mutex> guard(mutex_);
            before_sleep = before_sleep_;
        }
        if (before_sleep) {
            (*before_sleep)();
        }
        if (sleeps_advance_.load()) {
            if (duration > std::chrono::nanoseconds::zero()) advance(duration);
            return;
        }
        std::unique_lock<std::mutex> guard(mutex_);
        if (duration <= std::chrono::nanoseconds::zero()) {
            return;
        }
        const auto deadline = saturating_deadline(duration);
        const auto id = next_id_++;
        waiters_.emplace(id,
                         Entry{deadline, nullptr, nullptr, std::this_thread::get_id(), note_registered(id), nullptr});
        ++wait_count_;
        count_cv_.notify_all();
        sleep_cv_.wait(guard, [this, deadline] { return now_ >= deadline; });
        waiters_.erase(id);
    }

    /**
     * Moves virtual time forward by `d` (zero or positive; a negative `d`
     * throws std::invalid_argument), then wakes every waiter whose deadline
     * is at or before the new time (due when now() >= deadline), and only
     * those. Returns how many wait_for waiters it notified (sleepers are not
     * counted); a due waiter that left its wait before advance() reached it
     * is not notified and not counted. The thread of every due waiter,
     * sleepers and such a waiter included, is tracked from the time step
     * until it registers its next wait or exits (see
     * wait_for_woken_settled()).
     *
     * For each due wait_for waiter it takes that waiter's mutex, calls
     * notify_all() on its cv, and releases the mutex, so the notify cannot
     * fall between the waiter's predicate check and its block (decision
     * 0005). Lock order: a waiter holds its own mutex and then takes
     * mutex_, so advance() never holds mutex_ while taking a waiter's mutex:
     * it collects the due waiters under mutex_, releases it, then visits
     * each one, re-checking under the waiter's mutex that the entry is still
     * registered.
     */
    std::size_t advance(std::chrono::nanoseconds d) {
        if (d < std::chrono::nanoseconds::zero()) {
            throw std::invalid_argument("FakeTaskClock::advance: negative duration");
        }
        std::vector<std::pair<std::uint64_t, Entry>> due;
        {
            std::lock_guard<std::mutex> guard(mutex_);
            now_ += d;
            for (const auto& [id, entry] : waiters_) {
                if (now_ >= entry.deadline) {
                    // Tracked from the moment it is due, not from its visit
                    // below: a waiter may leave on its own before that visit.
                    note_woken(entry.thread);
                    if (entry.mutex != nullptr) {
                        due.emplace_back(id, entry);
                    }
                }
            }
            // Sleepers wait on mutex_ itself, so this notify cannot be lost.
            sleep_cv_.notify_all();
        }
        std::size_t notified = 0;
        for (const auto& [id, entry] : due) {
            std::lock_guard<std::mutex> waiter_lock(*entry.mutex);
            bool registered = false;
            {
                std::lock_guard<std::mutex> guard(mutex_);
                registered = waiters_.count(id) != 0;
            }
            if (registered) {
                entry.cv->notify_all();
                ++notified;
            }
        }
        return notified;
    }

    /// Blocks the test thread until every thread that advance() woke has
    /// registered its next wait on this clock or exited, or until
    /// `real_timeout` of real time passes; returns whether that happened.
    /// A test that steps a task through consecutive waits calls it after
    /// each advance(), so the next advance() never lands while a task is
    /// between two waits and stamps its next deadline from a later now
    /// (open-astro#743). A woken thread that blocks on something other than
    /// this clock keeps it false until the bound.
    bool wait_for_woken_settled(std::chrono::milliseconds real_timeout) {
        std::unique_lock<std::mutex> guard(tracker_->mutex);
        return tracker_->cv.wait_for(guard, real_timeout, [this] { return tracker_->woken.empty(); });
    }

    /// The same for one thread: the others may stay woken, such as one that is blocked off this clock on purpose.
    bool wait_for_thread_settled(std::thread::id thread, std::chrono::milliseconds real_timeout) {
        std::unique_lock<std::mutex> guard(tracker_->mutex);
        return tracker_->cv.wait_for(guard, real_timeout,
                                     [this, thread] { return tracker_->woken.count(thread) == 0; });
    }

    /// The cleanup after a stepping loop failed its rendezvous: advance()s by `step`, each time waiting up to 100 ms
    /// for the woken threads to settle, until `done()` holds or `real_timeout` of real time passes; returns done().
    /// It steps without a rendezvous, so a thread that reaches this clock late still wakes and the test can join it
    /// instead of hanging in join() (open-astro#1949).
    bool drain_until(const std::function<bool()>& done, std::chrono::nanoseconds step,
                     std::chrono::milliseconds real_timeout) {
        const auto deadline = std::chrono::steady_clock::now() + real_timeout;
        while (!done() && std::chrono::steady_clock::now() < deadline) {
            advance(step);
            wait_for_woken_settled(std::chrono::milliseconds(100));
        }
        return done();
    }

    /// Blocks the test thread until at least `n` waiters (wait_for and
    /// sleep_for together) are registered, or until `real_timeout` of real
    /// time passes; returns whether `n` was reached. The rendezvous that
    /// replaces sleep-and-hope in tests.
    bool wait_for_waiters(std::size_t n, std::chrono::milliseconds real_timeout) {
        std::unique_lock<std::mutex> guard(mutex_);
        return count_cv_.wait_for(guard, real_timeout, [this, n] { return waiters_.size() >= n; });
    }

    /// Blocks the test thread until `thread` has a wait (wait_for or
    /// sleep_for) registered on this clock, or until `real_timeout` of real
    /// time passes; returns whether it did. wait_for_waiters() counts every
    /// waiter, so it cannot tell a task that has just started its wait from
    /// another thread that was already parked, such as a driver's status
    /// poll; this names the thread.
    bool wait_for_waiter_thread(std::thread::id thread, std::chrono::milliseconds real_timeout) {
        std::unique_lock<std::mutex> guard(mutex_);
        return count_cv_.wait_for(guard, real_timeout, [this, thread] {
            return std::any_of(waiters_.begin(), waiters_.end(),
                               [thread](const auto& waiter) { return waiter.second.thread == thread; });
        });
    }

    /// The number of util::AsyncOperation bodies started on this clock so far. A start is counted before start()
    /// returns, so a snapshot taken before a command and wait_for_started_tasks() after it name the command's bodies.
    std::size_t task_start_count() const {
        std::lock_guard<std::mutex> guard(mutex_);
        return task_starts_.size();
    }

    /// Blocks the test thread until at least `count` bodies were started since the snapshot `since`
    /// (task_start_count()) and each of those has a wait registered on this clock, or until `real_timeout` of real time
    /// passes; returns whether they do. Unlike wait_count(), another thread's next wait does not count for a body that
    /// has not run yet; unlike wait_for_quiescent(), a body started earlier may still be off the clock. A body that
    /// returned keeps it false.
    bool wait_for_started_tasks(std::size_t since, std::size_t count, std::chrono::milliseconds real_timeout) {
        std::unique_lock<std::mutex> guard(mutex_);
        return count_cv_.wait_for(guard, real_timeout, [this, since, count] {
            if (task_starts_.size() < since + count) return false;
            return std::all_of(task_starts_.begin() + static_cast<std::ptrdiff_t>(since), task_starts_.end(),
                               [this](std::thread::id body) {
                                   return std::any_of(waiters_.begin(), waiters_.end(), [body](const auto& waiter) {
                                       return waiter.second.thread == body;
                                   });
                               });
        });
    }

    /// Blocks the test thread until a thread outside `others` has a wait registered on this clock, or until
    /// `real_timeout` of real time passes; returns whether one did. `others` is the threads that were parked before
    /// the operation started (waiter_threads()), such as a driver's status poll, so a stepping loop advances only
    /// while the operation's own thread waits, whichever thread runs it.
    bool wait_for_waiter_other_than(const std::set<std::thread::id>& others, std::chrono::milliseconds real_timeout) {
        std::unique_lock<std::mutex> guard(mutex_);
        return count_cv_.wait_for(guard, real_timeout, [this, &others] {
            return std::any_of(waiters_.begin(), waiters_.end(),
                               [&others](const auto& waiter) { return others.count(waiter.second.thread) == 0; });
        });
    }

    /// Snapshot before a stepping call starts. Each live thread keeps the ID of its first registered wait.
    std::uint64_t waiter_snapshot() const {
        std::lock_guard<std::mutex> guard(mutex_);
        return next_id_;
    }

    bool has_new_waiter_since(std::uint64_t snapshot) const {
        std::lock_guard<std::mutex> guard(mutex_);
        return std::any_of(waiters_.begin(), waiters_.end(),
                           [snapshot](const auto& waiter) { return waiter.second.first_wait >= snapshot; });
    }

    /// Blocks the test thread until the clock is quiet, or until `real_timeout` of real time passes; returns whether
    /// it is. Quiet: every live thread that has waited on this clock, the caller excepted, has a wait registered now,
    /// and at least one such thread exists; no util::AsyncOperation body is still before its first wait; none that
    /// advance() woke is between two waits; and no registered wait has its predicate already true (a notify reached it
    /// and it has not run yet). So a stepping loop needs no count of the driver's threads (open-astro#3777). It cannot
    /// see a thread the test itself started until that thread first waits here. A known thread that blocks off this
    /// clock keeps it false until the bound.
    ///
    /// Each registered wait's predicate runs here, on the test thread, under that waiter's own mutex (a driver's
    /// mutex): a predicate must have no side effects and take no other lock. A waiter's mutex that another thread
    /// keeps is not waited for: the clock counts as not quiet, and the call still ends at `real_timeout` (#3784).
    bool wait_for_quiescent(std::chrono::milliseconds real_timeout) {
        const auto self = std::this_thread::get_id();
        const auto quiet = [this, self] {
            std::lock_guard<std::mutex> guard(mutex_);
            std::lock_guard<std::mutex> tracked(tracker_->mutex);
            if (!tracker_->woken.empty() || !tracker_->started.empty()) return false;
            bool any = false;
            for (const auto& known : tracker_->first_waits) {
                if (known.first == self) continue;
                const bool parked = std::any_of(waiters_.begin(), waiters_.end(), [&known](const auto& waiter) {
                    return waiter.second.thread == known.first;
                });
                if (!parked) return false;
                any = true;
            }
            return any;
        };
        // A notified waiter stays registered until it runs, so its predicate is read here, under its own mutex as
        // advance() visits it: the entry, and the predicate with it, is removed only under that mutex.
        const auto leaving = [this] {
            std::vector<std::pair<std::uint64_t, Entry>> waits;
            {
                std::lock_guard<std::mutex> guard(mutex_);
                for (const auto& waiter : waiters_) {
                    if (waiter.second.mutex != nullptr) waits.emplace_back(waiter);
                }
            }
            return std::any_of(waits.begin(), waits.end(), [this](const auto& waiter) {
                // Not lock(): a driver that keeps its mutex would hang the test past `real_timeout`.
                const std::unique_lock<std::mutex> waiter_lock(*waiter.second.mutex, std::try_to_lock);
                if (!waiter_lock.owns_lock()) return true;
                {
                    std::lock_guard<std::mutex> guard(mutex_);
                    if (waiters_.count(waiter.first) == 0) return true;  // it left since the copy
                }
                return (*waiter.second.pred)();
            });
        };
        // Polled: a thread's exit and a registration are signalled on two different condition variables.
        const auto deadline = std::chrono::steady_clock::now() + real_timeout;
        // quiet() again after leaving(): a wait that ended before its visit may have left its thread off the clock.
        while (!quiet() || leaving() || !quiet()) {
            if (std::chrono::steady_clock::now() >= deadline) return false;
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        return true;
    }

    /// The number of waiters (wait_for and sleep_for) registered now.
    std::size_t waiter_count() const {
        std::lock_guard<std::mutex> guard(mutex_);
        return waiters_.size();
    }

    /// The threads that have a wait (wait_for or sleep_for) registered now.
    std::set<std::thread::id> waiter_threads() const {
        std::lock_guard<std::mutex> guard(mutex_);
        std::set<std::thread::id> threads;
        for (const auto& waiter : waiters_) threads.insert(waiter.second.thread);
        return threads;
    }

private:
    struct Entry {
        clock::time_point deadline;
        std::mutex* mutex;                  // the caller's mutex; null for a sleep_for waiter
        std::condition_variable* cv;        // the caller's cv; null for a sleep_for waiter
        std::thread::id thread;             // the thread that registered it
        std::uint64_t first_wait;           // first wait ID for this thread on this clock
        const std::function<bool()>* pred;  // the caller's predicate; null for a sleep_for waiter
    };

    // The threads advance() woke that have not yet registered their next
    // wait or exited. Shared with a thread_local exit hook in each waiting
    // thread, which may outlive the clock. Lock order: mutex_, then this.
    struct WokenTracker {
        std::mutex mutex;
        std::condition_variable cv;
        std::set<std::thread::id> woken;
        std::map<std::thread::id, std::uint64_t> first_waits;
        std::set<std::thread::id> started;  // AsyncOperation bodies that have not waited on this clock yet
        std::set<std::thread::id> bodies;   // AsyncOperation bodies that have not returned
    };

    // Erases the thread from every live tracker it waited on when it exits.
    struct ExitHook {
        std::thread::id thread = std::this_thread::get_id();
        std::vector<std::weak_ptr<WokenTracker>> trackers;
        ExitHook() = default;
        ExitHook(const ExitHook&) = delete;
        ExitHook& operator=(const ExitHook&) = delete;
        ~ExitHook() {
            for (const auto& weak : trackers) {
                if (const auto tracker = weak.lock()) {
                    std::lock_guard<std::mutex> guard(tracker->mutex);
                    tracker->woken.erase(thread);
                    tracker->first_waits.erase(thread);
                    tracker->started.erase(thread);
                    tracker->bodies.erase(thread);
                    tracker->cv.notify_all();
                }
            }
        }
    };

    // Caller holds mutex_. The calling thread has registered a wait: it is
    // no longer between waits, and its exit is hooked.
    std::uint64_t note_registered(std::uint64_t id) {
        hook_exit();
        const auto self = std::this_thread::get_id();
        std::lock_guard<std::mutex> guard(tracker_->mutex);
        tracker_->started.erase(self);
        if (tracker_->woken.erase(self) != 0) {
            tracker_->cv.notify_all();
        }
        return tracker_->first_waits.try_emplace(self, id).first->second;
    }

    // Makes the calling thread's exit erase it from this clock's tracker.
    void hook_exit() {
        thread_local ExitHook hook;
        std::erase_if(hook.trackers, [](const auto& weak) { return weak.expired(); });
        bool hooked = false;
        for (const auto& weak : hook.trackers) {
            hooked = hooked || (!weak.owner_before(tracker_) && !tracker_.owner_before(weak));
        }
        if (!hooked) {
            hook.trackers.push_back(tracker_);
        }
    }

    // Caller holds mutex_.
    void note_woken(std::thread::id thread) {
        std::lock_guard<std::mutex> guard(tracker_->mutex);
        tracker_->woken.insert(thread);
    }

    void note_body_woken(std::thread::id thread) {
        std::lock_guard<std::mutex> guard(tracker_->mutex);
        if (tracker_->bodies.count(thread) != 0) tracker_->woken.insert(thread);
    }

    // Caller holds mutex_. Clamps instead of overflowing on a huge timeout.
    clock::time_point saturating_deadline(std::chrono::nanoseconds timeout) const {
        const auto headroom = clock::time_point::max() - now_;
        if (timeout >= headroom) {
            return clock::time_point::max();
        }
        return now_ + std::chrono::duration_cast<clock::duration>(timeout);
    }

    std::shared_ptr<const BeforeBlock> hook_copy() const {
        std::lock_guard<std::mutex> guard(mutex_);
        return before_block_;
    }

    std::shared_ptr<const AfterWake> wake_hook_copy() const {
        std::lock_guard<std::mutex> guard(mutex_);
        return after_wake_;
    }

    bool reached(clock::time_point deadline) const {
        std::lock_guard<std::mutex> guard(mutex_);
        return now_ >= deadline;
    }

    mutable std::mutex mutex_;
    std::condition_variable sleep_cv_;
    mutable std::condition_variable count_cv_;  // notified from now(), which is const
    clock::time_point now_{};
    mutable std::uint64_t now_calls_ = 0;
    std::uint64_t wait_count_ = 0;
    std::uint64_t next_id_ = 0;
    std::map<std::uint64_t, Entry> waiters_;
    std::shared_ptr<WokenTracker> tracker_ = std::make_shared<WokenTracker>();
    std::vector<std::thread::id> task_starts_;  // every AsyncOperation body started, in order
    std::set<std::thread::id> bodyless_;  // spawn_without_body() threads whose task_started() is still to come
    std::shared_ptr<const BeforeBlock> before_block_;            // guarded by mutex_
    std::shared_ptr<const std::function<void()>> before_sleep_;  // guarded by mutex_
    std::shared_ptr<const std::function<void()>> before_now_;    // guarded by mutex_
    std::shared_ptr<const AfterWake> after_wake_;                // guarded by mutex_
    std::atomic<bool> sleeps_advance_{false};
    std::atomic<bool> track_task_starts_{false};
    std::atomic<bool> track_notified_waits_{false};
};

// Run a hook on the test thread after sampling time. A hook can remove itself or call the driver
// again. Other threads delegate directly to the fake so its poll can run while the hook is armed.
struct TaskClockWithReadHook final : alpacacore::util::TaskClock {
    const std::thread::id owner{std::this_thread::get_id()};
    FakeTaskClock inner;
    std::function<void()> on_now;
    clock::time_point now() const override {
        const auto t = inner.now();
        if (std::this_thread::get_id() == owner) {
            const auto hook = on_now;
            if (hook) hook();
        }
        return t;
    }
    bool wait_for(std::unique_lock<std::mutex>& l, std::condition_variable& cv, std::chrono::nanoseconds t,
                  const std::function<bool()>& p) override {
        return inner.wait_for(l, cv, t, p);
    }
    void sleep_for(std::chrono::nanoseconds d) override { inner.sleep_for(d); }
};

}  // namespace alpacacore::test
