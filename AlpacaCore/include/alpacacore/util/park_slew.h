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

#include <alpacacore/util/async_operation.h>
#include <alpacacore/util/motion_guards.h>
#include <alpacacore/util/task_clock.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <exception>
#include <functional>
#include <mutex>
#include <string>

namespace alpacacore::util {

/**
 * The asynchronous Park flow shared by the Celestron and SynScan telescope
 * drivers (ascom-contract.instructions.md, "Telescope Park / MoveAxis(axis, 0) are asynchronous
 * initiators"): dispatch the park GOTO, poll the hardware until the slew has
 * ended, check the mount landed at the park target, wait out the settle time, stop
 * tracking (also before the check with `stop_tracking_on_arrival`), then publish AtPark
 * and Slewing in one locked step. The driver keeps what differs between mounts (the target, the wire commands, the
 * state it clears) in the hooks.
 *
 * Every hook is entered and left with the driver mutex held. The flow itself
 * releases the mutex around each wait, so the HTTP getters stay responsive. A
 * hook may release the mutex around a blocking call into the hardware if it
 * takes it again before it returns or throws; the driver then supplies
 * `superseded` (below), because a newer operation can take the state meanwhile.
 */
struct ParkSlewHooks {
    /// True while the park is still wanted: connected and not aborted or
    /// unparked meanwhile. When false the canceller owns the state.
    std::function<bool()> still_parking;
    /// Optional; empty means never superseded. True once a newer operation owns
    /// the slot's state (the body is Superseded). The flow then ends with
    /// `abandon()` and runs neither `fail` nor `complete`, which would write
    /// over that operation; it is checked after each hook that may have
    /// released the mutex.
    std::function<bool()> superseded;
    /// Drops the parking state; run when the body is cancelled or superseded
    /// (a driver whose hook sets `superseded` leaves the state alone then).
    std::function<void()> abandon;
    /// Sends the park GOTO. May throw.
    std::function<void()> dispatch;
    /// Reads the hardware's own slewing state.
    std::function<bool()> poll_slewing;
    /// Stops tracking at the park position. May throw.
    std::function<void()> stop_tracking;
    /// The park position is fixed to the ground (an azimuth and altitude, or an hour angle): tracking stops before the
    /// position check and the settle time, because a mount that tracks leaves it (#4015), and again after the settle
    /// time, so `stop_tracking` runs twice. When false the target is an RA and Dec: tracking stops only after the
    /// settle time, so an AbortSlew or an Unpark in it leaves Tracking as it was.
    bool stop_tracking_on_arrival = false;
    /// A failed step: stop hardware and record failure while this body still
    /// owns the park. If cancelled or superseded, the newer operation owns state.
    std::function<void(const std::string&)> fail;
    /// Optional; empty means `fail`. The park ran past util::park_time_budget() (#2824): stop the hardware with a
    /// verified stop (util/motion_guards.h) and record the failure, as `fail` does.
    std::function<void(const std::string&)> fail_at_deadline;
    /// Optional; empty means no check. Reads where the mount landed and returns an empty string when it is within
    /// tolerance of the park target, else the failure message. Run before the settle time on every completion,
    /// because a mount that acked the GOTO and never moved ends the poll like one that arrived. Like the other hooks
    /// it may throw; it checks `superseded` itself when it releases the mutex.
    std::function<std::string()> verify_at_target;
    /// When set, a miss reported by `verify_at_target` repeats the whole flow once (dispatch to verify) before it
    /// fails, unless `repeat_allowed` refuses: a handset that ends a GOTO far off its aim lands on it when the GOTO is
    /// sent again (#1105).
    bool repeat_on_miss = false;
    /// Optional; empty means the repeat is allowed. Asked only after `verify_at_target` reports a miss, when
    /// `repeat_on_miss` is set: false fails the park with the miss and "; the GOTO was not repeated", because a GOTO
    /// the mount refused or a limit stopped short is not sent again (#2763). Like the other hooks it checks
    /// `superseded` itself when it releases the mutex.
    std::function<bool()> repeat_allowed;
    /// Publishes AtPark true and Slewing false in the same locked step.
    std::function<void()> complete;
};

/**
 * Body of the slot that parks the mount. `lock` is the driver mutex, held on
 * entry and on return. `settle_seconds` is the settle time after the landing check.
 */
inline void run_park_slew(OperationContext& ctx, std::unique_lock<std::mutex>& lock, TaskClock& clock,
                          int settle_seconds, const ParkSlewHooks& hooks) {
    if (ctx.stop_reason() != StopReason::None || !hooks.still_parking()) {
        hooks.abandon();
        return;
    }
    try {
        hooks.dispatch();
    } catch (const std::exception& ex) {
        hooks.fail(std::string("Park slew dispatch failed: ") + ex.what());
        return;
    } catch (...) {
        hooks.fail("Park slew dispatch failed with unknown exception");
        return;
    }
    if (hooks.superseded && hooks.superseded()) {
        hooks.abandon();
        return;
    }
    // Poll for completion with the mutex released between polls so the HTTP
    // getters (Slewing, RightAscension, ...) stay responsive.
    const auto timeout = park_time_budget();  // #2824: the shared slew budget
    const auto start = clock.now();
    const auto start_grace = std::chrono::seconds(2);
    bool saw_slewing = false;
    while (true) {
        lock.unlock();
        const bool keep_going = ctx.wait_for(std::chrono::milliseconds(250));
        lock.lock();
        // Cancelled (disconnect / destruction / newer initiator), aborted, or
        // unparked meanwhile: the canceller owns the state.
        if (!keep_going || !hooks.still_parking()) {
            hooks.abandon();
            return;
        }
        bool still_slewing = false;
        try {
            still_slewing = hooks.poll_slewing();
        } catch (const std::exception& ex) {
            hooks.fail(std::string("Park slew status polling failed: ") + ex.what());
            return;
        } catch (...) {
            hooks.fail("Park slew status polling failed: unknown exception");
            return;
        }
        if (ctx.stop_reason() != StopReason::None || !hooks.still_parking()) {
            hooks.abandon();
            return;
        }
        if (still_slewing) {
            saw_slewing = true;
        } else {
            if (!saw_slewing && (clock.now() - start) < start_grace) {
                continue;
            }
            break;
        }
        if (clock.now() - start >= timeout) {
            const auto seconds = std::chrono::duration_cast<std::chrono::seconds>(timeout).count();
            const std::string message = "Park slew timed out after " + std::to_string(seconds) + "s";
            (hooks.fail_at_deadline ? hooks.fail_at_deadline : hooks.fail)(message);
            return;
        }
    }
    // False when the park has ended: the stop failed, or a newer operation took over.
    const auto stop_tracking = [&hooks] {
        try {
            hooks.stop_tracking();
        } catch (const std::exception& ex) {
            hooks.fail(std::string("Park: stopping tracking failed: ") + ex.what());
            return false;
        } catch (...) {
            hooks.fail("Park: stopping tracking failed with unknown exception");
            return false;
        }
        if (hooks.superseded && hooks.superseded()) {
            hooks.abandon();
            return false;
        }
        return true;
    };
    if (hooks.stop_tracking_on_arrival && !stop_tracking()) {
        return;
    }
    // Checked before the settle time (#4015): a mount that does not track drifts from the park target in RA.
    std::string miss;
    // A check that throws fails the park at once: a repeat GOTO would not fix a position that cannot be read.
    std::string check_error;
    if (hooks.verify_at_target) {
        try {
            miss = hooks.verify_at_target();
        } catch (const std::exception& ex) {
            check_error = std::string("Park: position check failed: ") + ex.what();
        } catch (...) {
            check_error = "Park: position check failed with unknown exception";
        }
        if (hooks.superseded && hooks.superseded()) {
            hooks.abandon();
            return;
        }
    }
    const bool settles = settle_seconds > 0 && check_error.empty() && miss.empty();
    if (settles) {
        lock.unlock();
        const bool keep_going = ctx.wait_for(std::chrono::seconds(settle_seconds));
        lock.lock();
        if (!keep_going || !hooks.still_parking()) {
            hooks.abandon();
            return;
        }
    }
    // A missed park stops tracking too, before its repeat or its failure. Tracking that stopped on arrival is stopped
    // again after a settle time: a mount that does not answer then fails the park, and a client's Tracking=true ends.
    if ((settles || !hooks.stop_tracking_on_arrival) && !stop_tracking()) {
        return;
    }
    if (!check_error.empty()) {
        hooks.fail(check_error);
        return;
    }
    if (!miss.empty()) {
        if (hooks.repeat_on_miss && (!hooks.repeat_allowed || hooks.repeat_allowed())) {
            ParkSlewHooks again = hooks;
            again.repeat_on_miss = false;
            run_park_slew(ctx, lock, clock, settle_seconds, again);
            return;
        }
        hooks.fail(hooks.repeat_on_miss ? miss + "; the GOTO was not repeated" : miss);
        return;
    }
    hooks.complete();
}

/**
 * Stops a park slew: cancels the GOTO, then both axes to rate 0. Each stop is
 * tried on its own so one failure does not skip the others. Returns the first
 * failure's message, or an empty string when every stop was answered (#742).
 * `Protocol` offers cancel_goto() and move_axis_fixed_rate(axis, rate).
 */
template <typename Protocol>
// `first_error` is the result, a by-value parameter callers leave at its default: a local returned by NRVO leaves its
// exception cleanup alone on the closing brace, which gcov counts as a line no test runs (#2896).
std::string stop_goto_and_axes(Protocol& protocol, std::string first_error = {}) {
    const auto try_stop = [&first_error](auto&& stop) {
        try {
            stop();
        } catch (const std::exception& ex) {
            if (first_error.empty()) {
                first_error = ex.what();
            }
        } catch (...) {
            if (first_error.empty()) {
                first_error = "unknown exception";
            }
        }
    };
    try_stop([&protocol] { protocol.cancel_goto(); });
    try_stop([&protocol] { protocol.move_axis_fixed_rate(0, 0); });
    try_stop([&protocol] { protocol.move_axis_fixed_rate(1, 0); });
    return first_error;
}

}  // namespace alpacacore::util
