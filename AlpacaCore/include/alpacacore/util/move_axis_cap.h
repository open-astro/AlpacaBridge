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

#include <alpacacore/alpaca_errors.h>
#include <alpacacore/util/async_operation.h>
#include <alpacacore/util/hold_window.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/util/motion_guards.h>
#include <alpacacore/util/task_clock.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <exception>
#include <functional>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <utility>

namespace alpacacore::util {

/**
 * The MoveAxis cap of a telescope's two axes (#2651, #3304): a MoveAxis that no newer MoveAxis renews within its
 * limit is stopped, verified, and the outcome is handed to the driver for Slewing. A plain member of the driver
 * (decision 0013 rule 5), one slot per axis (decision 0006).
 *
 * Invariant: for each axis, at most one cap body owns the axis's latest arm, and only that body sends the cap stop and
 * reports an outcome; a start the slot refuses stops the axis (unless a newer command owns it) and throws.
 *
 * The driver:
 * - calls arm() under its state lock when the move went out, and keeps the Ticket;
 * - calls start() later with no driver lock held (decision 0006 rule 4), with a Body that carries its own context;
 * - calls cancel() or cancel_all() under its state lock at a stop, AbortSlew or connect/disconnect (never a join,
 *   decision 0006 rule 3), and join() with no driver lock held, under transition_mutex_ or in its destructor.
 *
 * Locks: the shared state is atomic serials, so arm(), cancel(), cancel_all(), latest() and stop_begun() take no lock
 * of the module's beyond the slot mutex that AsyncOperation::cancel() takes as a leaf. start() takes the axis's start
 * lock first, with no driver lock held, and keeps it across the start and a refused start's emergency stop, so two
 * starts on one axis run one at a time. The order is start lock -> driver locks -> slot mutex. The hooks and the
 * outcome run with no lock of the module's held; the emergency stop runs under the start lock. A Body callback never
 * calls start() or join() on the module: start() would take the start lock again, and join() would wait on the calling
 * body.
 */
class MoveAxisCap {
public:
    enum class Outcome : std::uint8_t { Stopped, StopFailed };

    /// An unverified stop adds to the failure Slewing already reports, in order of occurrence (#4194).
    /// The driver decides under its own lock whether this cap still owns the report.
    static std::string report(Outcome outcome, const std::string& previous, const std::string& text) {
        return outcome == Outcome::StopFailed && !previous.empty() ? previous + "; " + text : text;
    }

    /// One arm of one axis: the token its start() must still hold. A later arm or a cancel of the axis retires it.
    /// Serials start at 1, so a default Ticket is never the latest arm.
    struct Ticket {
        int axis = 0;
        HoldWindow window;
        std::chrono::nanoseconds limit{};
        std::uint64_t serial = 0;
    };

    /// What one start runs. Per start, so the callbacks can carry the driver's own context (a claim, a move id).
    /// Rule: the hooks' stop and the outcome each re-check, under the driver's own lock, that this move still owns
    /// the axis (connected, not cancelled or superseded, the jog still the one this body capped) before they send or
    /// keep anything. latest() is no substitute: a body can start for a ticket a cancel has just retired.
    struct Body {
        /// The verified stop's hooks, built on the body's thread as it starts; they run once the limit has passed.
        std::function<StopVerifyHooks(OperationContext&)> hooks;
        /// Called once on the body's thread, with no lock of the module held, when the deadline passed and the stop
        /// ran: Stopped with the text to keep, or StopFailed with the failure text. Not called for a body that was
        /// cancelled or superseded first. The driver takes its own lock and checks that it still owns the axis.
        std::function<void(const OperationContext&, Outcome, const std::string& text)> outcome;
        /// Called when the slot refuses the start, with no lock of the module's held except the start lock. Stops
        /// the axis and returns true, or returns false having sent nothing when a newer command owns the axis (the
        /// driver checks latest() under its own lock); throws when the stop failed. start() then throws in every
        /// case: "the cap could not start (...)", plus "; the axis was stopped" after true, nothing more after false,
        /// or "; the emergency stop failed: ..." after a throw.
        std::function<bool()> emergency_stop;
        /// Optional: checked every `early_stop_interval` while the window runs, on the body's thread with no lock of
        /// the module held. A text means the move must stop now, before its limit (iOptron's altitude floor, #2770):
        /// the verified stop runs at once, and the outcome is Stopped with that text, or StopFailed with
        /// "<text>; the stop failed: <why>". Empty, or with no positive interval, the body waits out the window alone.
        std::function<std::optional<std::string>(OperationContext&)> early_stop = {};
        std::chrono::nanoseconds early_stop_interval{};
        /// Optional: how long the verified stop may take, for a mount that decelerates for longer than
        /// kStopVerifyBudget (OnStep's base slew rate). Read on the body's thread when the stop starts.
        std::function<std::chrono::milliseconds()> stop_budget = {};
    };

    /// `vendor` names the slots and the log component; `stopped_phrase` ends the kept text ("the driver stopped it").
    MoveAxisCap(const std::string& vendor, TaskClock& clock, std::string stopped_phrase)
        : vendor_(vendor),
          clock_(clock),
          stopped_phrase_(std::move(stopped_phrase)),
          slots_{{{vendor + " MoveAxis cap 0", generations_[0], clock},
                  {vendor + " MoveAxis cap 1", generations_[1], clock}}} {}

    MoveAxisCap(const MoveAxisCap&) = delete;
    MoveAxisCap& operator=(const MoveAxisCap&) = delete;

    /// Under the driver's state lock, once the move went out: retires the axis's earlier arm and its body (a renewal
    /// supersedes it) and returns the new ticket, whose window ends `limit` from now.
    Ticket arm(int axis, std::chrono::nanoseconds limit) {
        Ticket ticket{axis, {}, limit, serials_[axis].fetch_add(1) + 1};
        ticket.window.arm(clock_.now(), limit);
        slots_[axis].cancel();
        return ticket;
    }

    /// True while `ticket` is its axis's latest arm: one atomic load, so it may be called under the driver's state
    /// lock. It is a filter, not a guarantee: cancel() does not take the start lock, so a cancel can land between
    /// start()'s latest() check and the slot start, and a body can then start for a retired ticket. That is safe only
    /// because every Body re-checks ownership under the driver's own lock before it sends a stop and before it keeps
    /// an outcome (see Body).
    bool latest(const Ticket& ticket) const {
        return ticket.serial != 0 && serials_[ticket.axis].load() == ticket.serial;
    }

    /// With no driver lock held. Starts the body of `ticket` when it is still its axis's latest arm, else nothing.
    /// A start the slot refuses runs `body.emergency_stop` and throws DriverException.
    void start(const Ticket& ticket, const Body& body) {
        const std::lock_guard<std::mutex> start_lock(start_mutexes_[ticket.axis]);
        if (!latest(ticket)) {
            return;  // a newer MoveAxis, a stop, AbortSlew or a disconnect owns the axis
        }
        try {
            slots_[ticket.axis].start([this, ticket, body](OperationContext& ctx) { run(ctx, ticket, body); });
        } catch (const std::exception& ex) {
            fail_closed(ticket, body, ex.what());
        }
    }

    /// Under the driver's state lock: retires the axis's arm and cancels its body. Never joins.
    void cancel(int axis) {
        serials_[axis].fetch_add(1);
        slots_[axis].cancel();
    }

    void cancel_all() {
        cancel(0);
        cancel(1);
    }

    /// True from the moment the latest arm of `axis` began to stop it, so with the driver's jog flag still set that
    /// stop is not verified: a Disconnect then owes a stop to the next Connect (#4029). A later arm or a cancel ends
    /// it, a join() does not.
    bool stop_begun(int axis) const {
        const std::uint64_t begun = begun_serials_[axis].load();
        return begun != 0 && serials_[axis].load() == begun;
    }

    /// With no driver lock held (the bodies take it): cancels and joins both bodies.
    void join() {
        slots_[0].cancel_all_and_join();
        slots_[1].cancel_all_and_join();
    }

    void set_spawn_for_testing(const std::function<std::thread(std::function<void()>)>& spawn) {
        slots_[0].set_spawn_for_testing(spawn);
        slots_[1].set_spawn_for_testing(spawn);
    }

private:
    void run(OperationContext& ctx, const Ticket& ticket, const Body& body) {
        // The start of every text the cap keeps.
        const std::string ran = "MoveAxis on axis " + std::to_string(ticket.axis) + " ran " +
                                std::to_string(std::chrono::duration_cast<std::chrono::seconds>(ticket.limit).count()) +
                                " s, the longest allowed";
        std::string stopped = ran + "; " + stopped_phrase_;
        std::string prefix = ran;
        try {
            const StopVerifyHooks hooks = body.hooks(ctx);
            const auto stop_budget = [&] { return body.stop_budget ? body.stop_budget() : kStopVerifyBudget; };
            const bool checks = body.early_stop && body.early_stop_interval > std::chrono::nanoseconds::zero();
            for (auto now = clock_.now(); ticket.window.active(now); now = clock_.now()) {
                std::chrono::nanoseconds wait = ticket.window.until() - now;
                if (checks) wait = std::min(wait, body.early_stop_interval);
                if (!ctx.wait_for(wait)) {
                    return;  // cancelled or superseded: a newer command owns the axis
                }
                if (!checks) continue;
                if (std::optional<std::string> text = body.early_stop(ctx)) {
                    stopped = *text;
                    prefix = std::move(*text);
                    begun_serials_[ticket.axis].store(ticket.serial);
                    if (!run_verified_stop(ctx, clock_, hooks, stop_budget())) return;
                    throw AlpacaException(stopped, AlpacaError::DriverException);
                }
            }
            begun_serials_[ticket.axis].store(ticket.serial);
            static_cast<void>(enforce_motion_deadline(ctx, clock_, ticket.window, hooks, stopped, stop_budget()));
        } catch (const AlpacaException& ex) {
            if (ex.what() == stopped) {
                body.outcome(ctx, Outcome::Stopped, stopped);
            } else {
                body.outcome(ctx, Outcome::StopFailed, prefix + "; the stop failed: " + ex.what());
            }
        }
    }

    [[noreturn]] void fail_closed(const Ticket& ticket, const Body& body, const std::string& why) {
        std::string text =
            "MoveAxis on axis " + std::to_string(ticket.axis) + ": the cap could not start (" + why + ")";
        try {
            if (body.emergency_stop()) {
                text += "; the axis was stopped";
            }
        } catch (const std::exception& stop_error) {
            text += std::string("; the emergency stop failed: ") + stop_error.what();
        }
        ALPACA_LOG_WARN(vendor_, text);
        throw AlpacaException(text, AlpacaError::DriverException);
    }

    std::string vendor_;
    TaskClock& clock_;
    std::string stopped_phrase_;
    std::array<std::atomic<std::uint64_t>, 2> serials_{};
    std::array<std::atomic<std::uint64_t>, 2> begun_serials_{};  // the serial of the last arm whose stop began
    std::array<std::mutex, 2> start_mutexes_;
    // A generation of its own per axis, so a renewal on one axis never supersedes the other's body. The slots are
    // declared last, so they join their bodies before anything a body reads is destroyed.
    std::array<OperationGeneration, 2> generations_;
    std::array<AsyncOperation, 2> slots_;
};

}  // namespace alpacacore::util
