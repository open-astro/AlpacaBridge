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
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/hold_window.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/util/motion_policy.h>
#include <alpacacore/util/pointing.h>
#include <alpacacore/util/task_clock.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <exception>
#include <functional>
#include <limits>
#include <optional>
#include <string>
#include <string_view>
#include <utility>

// The shared telescope motion guards (#2405): protocol-neutral checks that make motion fail closed, the same on every
// mount. Every threshold is in util/motion_policy.h. A guard is a clock-free decision object (the caller passes the
// time, as util::ConsecutiveSettle and util::HoldWindow take theirs) or a free function over callbacks; none is a
// base class (decision 0013 rule 5). No guard takes a driver lock or does I/O itself (decision 0016): the driver's
// callbacks do the I/O and take the locks they need, with the driver mutex_ released around the wire.

namespace alpacacore::util {

using MotionTime = TaskClock::clock::time_point;

struct MountPosition {
    double ra_hours;
    double dec_degrees;
};

/// A position read and the task-clock time the device was read. A cached value carries the time it was measured.
struct PositionReading {
    MountPosition position;
    MotionTime measured_at;
};

/// The device's own motion flag and the task-clock time it was read.
struct MotionStatusReading {
    bool moving;
    MotionTime measured_at;
};

/// Axis movement: how far an axis turned between two reads, in arcsec. The larger per-axis difference: RA as the
/// shortest wrapped hour difference x 15, unprojected (no cos(Dec)), and Dec (#2396 AB-7). It tells whether a mount is
/// at rest: near the pole a turning RA axis hardly changes the pointing. Not the distance from a target, which is
/// landing_miss_arcsec() (#4147). +inf when a position is not finite, so a guard that compares it with `>` fails
/// closed: std::max would keep a NaN, and `NaN > tolerance` is false (#2464).
inline double axis_movement_arcsec(const MountPosition& a, const MountPosition& b) {
    const double ra = std::abs(shortest_ra_delta_hours(a.ra_hours, b.ra_hours)) * kPointingHoursToDegrees * 3600.0;
    const double dec = std::abs(a.dec_degrees - b.dec_degrees) * 3600.0;
    if (!std::isfinite(ra) || !std::isfinite(dec)) {
        return std::numeric_limits<double>::infinity();
    }
    return std::max(ra, dec);
}

/// Landing miss: how far a mount came to rest from its target, in arcsec, as the distance on the sky (great circle).
/// Near the pole a large difference in RA is a short distance (#4147). The fields can also hold azimuth / 15 and
/// altitude. 180 degrees when a position is not finite, so a guard that compares it with `>` fails closed.
inline double landing_miss_arcsec(const MountPosition& at, const MountPosition& target) {
    return angular_separation_arcsec(at.ra_hours * kPointingHoursToDegrees, at.dec_degrees,
                                     target.ra_hours * kPointingHoursToDegrees, target.dec_degrees);
}

/**
 * "The mount is still": two position reads at least kStillSampleSpacing apart that agree within
 * kStillToleranceArcsec. Keeps the earlier read of the pair and its time; a read that moved beyond the tolerance
 * becomes the new earlier read. A failed read (nullopt), or one measured before `not_before`, proves nothing. Not
 * thread-safe: the caller owns it.
 */
class StillnessCheck {
public:
    explicit StillnessCheck(MotionTime not_before) : not_before_(not_before) {}

    /// True when this read and the kept earlier one show the mount still.
    bool feed(const std::optional<PositionReading>& reading) {
        last_agreed_ = false;
        if (!reading || reading->measured_at < not_before_) {
            return false;
        }
        if (!have_anchor_ || axis_movement_arcsec(anchor_.position, reading->position) > kStillToleranceArcsec) {
            anchor_ = *reading;
            have_anchor_ = true;
            return false;
        }
        last_agreed_ = true;
        return reading->measured_at - anchor_.measured_at >= kStillSampleSpacing;
    }

    /// True when the last read fed agreed with the kept earlier one: the pair shows no motion so far, and only the
    /// time between them may be short of kStillSampleSpacing.
    bool last_read_agreed() const { return last_agreed_; }

    /// When the kept earlier read was measured. Meaningful only after last_read_agreed().
    MotionTime anchor_measured_at() const { return anchor_.measured_at; }

    /// Forgets the kept read; reads measured before `not_before` prove nothing from now on.
    void restart(MotionTime not_before) {
        not_before_ = not_before;
        have_anchor_ = false;
        last_agreed_ = false;
    }

private:
    MotionTime not_before_;
    // A plain value and a flag, not std::optional: GCC 14 at -O1 and above reports the optional's payload as maybe
    // uninitialized here (-Werror=maybe-uninitialized in the sanitizer and release builds).
    PositionReading anchor_{};
    bool have_anchor_ = false;
    bool last_agreed_ = false;
};

// ── Verified stop ────────────────────────────────────────────────────────────────────────────────────────────────

/// What the stop runner does after a poll.
enum class StopStep : std::uint8_t { Resend, Wait, Verified, Failed };

/// The error a stop that did not verify leaves for Slewing (#2405), on every mount.
inline constexpr const char* kStopNotVerifiedText = "AbortSlew: the mount still reports motion after 3 stops";

/**
 * The decision of a verified stop, clock-free. Verified when the status read shows no motion and the positions show
 * the mount still (StillnessCheck), all read after the latest stop was sent; a failed, unknown or stale read is never
 * verified. Each round lasts kStopVerifyBudget / kStopResendRounds, whatever the budget; a round that ends unverified
 * asks for a resend, until kStopResendRounds stops have gone out. After the last stop nothing more is sent: the check
 * keeps reading until the mount is verified, and fails when its round and `budget` since the first stop have both
 * passed. A round end (a resend or the failure) that falls while this round's status reads stopped and the last
 * position read agreed with the kept one waits for the next read instead, until kStillPairGrace after the kept read:
 * only the spacing between the two is missing (slow reads, kStillPairGrace). A driver whose mount decelerates for
 * longer than kStopVerifyBudget passes its own `budget` (OnStep, from its base slew rate): a longer budget only moves
 * the failure, the stops stay at about 0, 1 and 2 s.
 */
class StopVerifier {
public:
    /// `first_stop_sent`: when the first stop went out. `budget`: how long after it the check may keep watching
    /// before it fails (never less than the last round).
    explicit StopVerifier(MotionTime first_stop_sent, std::chrono::milliseconds budget = kStopVerifyBudget)
        : first_stop_sent_(first_stop_sent),
          round_started_(first_stop_sent),
          still_(first_stop_sent),
          budget_(budget) {}

    StopStep feed(MotionTime now, const std::optional<MotionStatusReading>& status,
                  const std::optional<PositionReading>& position) {
        const bool still = still_.feed(position);
        const bool status_stopped = status && !status->moving && status->measured_at >= round_started_;
        if (still && status_stopped) {
            return StopStep::Verified;
        }
        // In milliseconds: seconds divided by a round count would truncate (4 s / 3 is 1 s in whole seconds).
        const bool last_stop = stops_sent_ >= kStopResendRounds;
        if (now - round_started_ < round_ || (last_stop && now - first_stop_sent_ < budget_)) {
            return StopStep::Wait;
        }
        if (status_stopped && still_.last_read_agreed() && now - still_.anchor_measured_at() < kStillPairGrace) {
            return StopStep::Wait;
        }
        return last_stop ? StopStep::Failed : StopStep::Resend;
    }

    /// The stop went out again at `now`: a new round, and reads from before it prove nothing.
    void stop_resent(MotionTime now) {
        ++stops_sent_;
        round_started_ = now;
        still_.restart(now);
    }

    int stops_sent() const { return stops_sent_; }

private:
    static constexpr std::chrono::milliseconds round_ = kStopVerifyBudget / kStopResendRounds;
    MotionTime first_stop_sent_;
    MotionTime round_started_;
    StillnessCheck still_;
    std::chrono::milliseconds budget_;
    int stops_sent_ = 1;
};

/// The driver's side of a verified stop. Each callback takes the locks it needs (the runner holds none) and may
/// throw; a throw counts as a stop that may not have gone out, or a read that failed. A read returns nullopt when
/// the device's answer is unknown.
struct StopVerifyHooks {
    std::function<void()> send_stop;
    std::function<std::optional<MotionStatusReading>()> read_status;
    std::function<std::optional<PositionReading>()> read_position;
    /// Optional, no lock and no I/O: true while a newer motion command waits for the wire. A resend due then is held
    /// to the next poll, which the command uses to take over (superseding the check) or to fail (the resend then goes
    /// out); a held resend is not counted. For a driver whose initiators supersede the check only once they hold the
    /// wire (iOptron), so that they do not wait out a resend's stops.
    std::function<bool()> resend_deferred = nullptr;
};

/**
 * For the send_stop hook of a check that follows a stop its caller sent itself: true on the first call, which then
 * sends nothing. Throws there when that stop failed (`went_out` false), so run_verified_stop() verifies nothing before
 * a resend went out. False on each later call: the hook sends the stop. `first_call` starts true.
 */
inline bool caller_sent_first_stop(bool& first_call, bool went_out) {
    if (!std::exchange(first_call, false)) {
        return false;
    }
    if (!went_out) {
        throw AlpacaException("the stop before this check was not sent", AlpacaError::DriverException);
    }
    return true;
}

namespace detail {
template <typename Read>
auto read_or_unknown(const Read& read) -> decltype(read()) {
    try {
        return read();
    } catch (const std::exception& ex) {
        ALPACA_LOG_DEBUG("MotionGuards", std::string("stop verify: read failed: ") + ex.what());
    } catch (...) {
        ALPACA_LOG_DEBUG("MotionGuards", "stop verify: read failed: unknown exception");
    }
    return std::nullopt;
}

/// False when the hook threw: the stop may not have gone out.
inline bool send_stop_logged(const StopVerifyHooks& hooks) {
    try {
        hooks.send_stop();
        return true;
    } catch (const std::exception& ex) {
        ALPACA_LOG_WARN("MotionGuards", std::string("stop verify: the stop failed: ") + ex.what());
    } catch (...) {
        ALPACA_LOG_WARN("MotionGuards", "stop verify: the stop failed: unknown exception");
    }
    return false;
}
}  // namespace detail

/**
 * Runs a verified stop inside a slot body: sends the stop, polls every kStopVerifyPollInterval through `ctx`, and
 * resends as StopVerifier asks. While every send has thrown, no read verifies: an axis slower than the still tolerance
 * reads as stopped although no stop reached it. `clock` must be the slot's own TaskClock, the one `ctx` waits on: the
 * poll times come from `clock` and the waits from `ctx`, so two different clocks would desynchronise them. Returns true
 * when the stop is verified. Returns false, sending nothing more, as soon as the body is cancelled or superseded: the
 * canceller (AbortSlew, Disconnect) or the newer owner owns the mount from then on (decision 0006 rule 6). Throws
 * AlpacaException(DriverException, kStopNotVerifiedText) when the stop did not verify; the driver keeps it for Slewing.
 * `budget` is StopVerifier's: the stops stay at about 0, 1 and 2 s, and a longer budget only moves the failure (default
 * kStopVerifyBudget, so every other vendor is unchanged).
 */
inline bool run_verified_stop(OperationContext& ctx, TaskClock& clock, const StopVerifyHooks& hooks,
                              std::chrono::milliseconds budget = kStopVerifyBudget) {
    if (ctx.stop_reason() != StopReason::None) {
        return false;
    }
    bool stop_went_out = detail::send_stop_logged(hooks);
    StopVerifier verifier(clock.now(), budget);
    while (true) {
        if (!ctx.wait_for(kStopVerifyPollInterval)) {
            return false;
        }
        const auto status = detail::read_or_unknown(hooks.read_status);
        const auto position = detail::read_or_unknown(hooks.read_position);
        if (ctx.stop_reason() != StopReason::None) {
            return false;
        }
        switch (verifier.feed(clock.now(), stop_went_out ? status : std::nullopt, position)) {
            case StopStep::Verified:
                return true;
            case StopStep::Failed:
                throw AlpacaException(kStopNotVerifiedText, AlpacaError::DriverException);
            case StopStep::Resend:
                if (hooks.resend_deferred && hooks.resend_deferred()) {
                    ALPACA_LOG_DEBUG("MotionGuards", "stop verify: a motion command waits for the wire; resend held");
                    break;
                }
                stop_went_out = detail::send_stop_logged(hooks) || stop_went_out;
                verifier.stop_resent(clock.now());
                break;
            case StopStep::Wait:
                break;
        }
    }
}

// ── Slew deadline and MoveAxis cap ───────────────────────────────────────────────────────────────────────────────

/// The time a slew may take: kSlewDeadlineFactor x distance / rate + kSlewDeadlineMargin, at most kMaxSlewDuration.
/// An unknown, zero, negative or non-finite rate, or a distance that is negative or not finite, gives the cap.
inline std::chrono::nanoseconds slew_time_budget(double distance_degrees,
                                                 std::optional<double> rate_degrees_per_second) {
    const std::chrono::nanoseconds cap = kMaxSlewDuration;
    if (!rate_degrees_per_second || !std::isfinite(*rate_degrees_per_second) || *rate_degrees_per_second <= 0.0 ||
        !std::isfinite(distance_degrees) || distance_degrees < 0.0) {
        return cap;
    }
    const double seconds = kSlewDeadlineFactor * distance_degrees / *rate_degrees_per_second +
                           std::chrono::duration<double>(kSlewDeadlineMargin).count();
    if (!(seconds < std::chrono::duration<double>(cap).count())) {
        return cap;
    }
    return std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::duration<double>(seconds));
}

/// How long a mount that stopped at the end of a Park or FindHome may take to report parked or home (#3907). The status
/// can follow the end of the motion by a poll or two. Past this the mount stopped short of the position.
constexpr auto kArrivalStatusGrace = std::chrono::seconds(3);

/// The deadline of a Park (#2824): slew_time_budget() with no known rate, which is the kMaxSlewDuration cap. No mount
/// driver knows its slew rate, so the way to the park position does not shorten it.
inline std::chrono::nanoseconds park_time_budget() { return slew_time_budget(0.0, std::nullopt); }

/// A configured MoveAxis time limit in seconds: kMoveAxisDurationMin to kMoveAxisDurationMax, else InvalidValue
/// (never clamped). The default is kMaxMoveAxisDuration.
inline std::chrono::nanoseconds validate_move_axis_time_limit(double seconds) {
    if (!std::isfinite(seconds) || seconds < std::chrono::duration<double>(kMoveAxisDurationMin).count() ||
        seconds > std::chrono::duration<double>(kMoveAxisDurationMax).count()) {
        throw AlpacaException("MoveAxis time limit must be from " + std::to_string(kMoveAxisDurationMin.count()) +
                                  " to " + std::to_string(kMoveAxisDurationMax.count()) + " seconds",
                              AlpacaError::InvalidValue);
    }
    return std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::duration<double>(seconds));
}

/**
 * One poll of a timed motion (a slew with its slew_time_budget(), a MoveAxis with its limit), from a slot body.
 * `deadline` is the body's copy, armed when the motion was sent (decision 0022); it must be armed: a never-armed
 * (or cleared) window reads as already expired, so the first poll stops the mount. Returns true while the deadline has
 * not passed. Once it has, runs the verified stop and throws AlpacaException(DriverException, expired_text) for the
 * driver to keep for Slewing; a stop that does not verify throws kStopNotVerifiedText instead. Returns false when the
 * body was cancelled or superseded during the stop (run_verified_stop()).
 */
inline bool enforce_motion_deadline(OperationContext& ctx, TaskClock& clock, HoldWindow deadline,
                                    const StopVerifyHooks& hooks, const std::string& expired_text,
                                    std::chrono::milliseconds stop_budget = kStopVerifyBudget) {
    if (deadline.active(clock.now())) {
        return true;
    }
    if (!run_verified_stop(ctx, clock, hooks, stop_budget)) {
        return false;
    }
    throw AlpacaException(expired_text, AlpacaError::DriverException);
}

/**
 * The body of a timed motion's own slot (a MoveAxis cap, #2651): waits through `ctx` until `deadline` has passed, then
 * enforce_motion_deadline(). Returns, sending nothing, when the body was cancelled or superseded first (a renewal, a
 * stop, AbortSlew, a disconnect); throws as enforce_motion_deadline() once the deadline passed.
 */
inline void run_motion_deadline(OperationContext& ctx, TaskClock& clock, HoldWindow deadline,
                                const StopVerifyHooks& hooks, const std::string& expired_text) {
    for (auto now = clock.now(); deadline.active(now); now = clock.now()) {
        if (!ctx.wait_for(deadline.until() - now)) {
            return;
        }
    }
    static_cast<void>(enforce_motion_deadline(ctx, clock, deadline, hooks, expired_text));
}

// ── Landing gate ─────────────────────────────────────────────────────────────────────────────────────────────────

enum class Landing : std::uint8_t { Settling, Landed, FarMiss };

/**
 * Decides when a slew has landed, fed the position reads that follow the device's own slew-end (which may come early:
 * #2396). Settling until the mount is still (StillnessCheck); then Landed, or FarMiss when the still position is
 * more than kLandingFarMissArcsec from `target` on the sky (landing_miss_arcsec). A moving mount is never a far
 * miss, however far it still is. Holds the earlier read and its time, never waits, takes no lock; the driver keeps
 * Slewing true while it is Settling.
 */
class LandingGate {
public:
    LandingGate(MountPosition target, MotionTime not_before) : target_(target), still_(not_before) {}

    Landing feed(const std::optional<PositionReading>& reading) {
        if (!reading || !still_.feed(reading)) {
            return Landing::Settling;
        }
        return landing_miss_arcsec(reading->position, target_) > kLandingFarMissArcsec ? Landing::FarMiss
                                                                                       : Landing::Landed;
    }

private:
    MountPosition target_;
    StillnessCheck still_;
};

// ── Sync bound ───────────────────────────────────────────────────────────────────────────────────────────────────

/// A configured sync offset limit in degrees: kSyncOffsetMinDegrees to kSyncOffsetMaxDegrees, else InvalidValue
/// (never clamped). The default is kMaxSyncOffsetDegrees.
inline double validate_max_sync_offset_degrees(double degrees) {
    if (!std::isfinite(degrees) || degrees < kSyncOffsetMinDegrees || degrees > kSyncOffsetMaxDegrees) {
        throw AlpacaException("The sync offset limit must be from " +
                                  std::to_string(static_cast<int>(kSyncOffsetMinDegrees)) + " to " +
                                  std::to_string(static_cast<int>(kSyncOffsetMaxDegrees)) + " degrees",
                              AlpacaError::InvalidValue);
    }
    return degrees;
}

namespace detail {
inline std::string two_decimals(double value) {
    std::array<char, 32> text{};
    std::snprintf(text.data(), text.size(), "%.2f", value);
    return text.data();
}
}  // namespace detail

/**
 * Refuses a sync with InvalidValue when it would move the pointing from `current` to `target` by more than
 * `max_offset_degrees` as an angle on the sky (so a small sync near the pole, or from the CGX home at Dec +90 where RA
 * is undefined, is judged by how far the pointing really moves, never by minutes of RA), or, for a driver that keeps
 * the sync as an offset, leave `resulting_dec_degrees` beyond +/-90. Each limit itself is
 * accepted; a value that is not a number is refused. `label` names the member ("SyncToCoordinates"). Reads nothing; the
 * driver passes the position it holds.
 */
inline void check_sync_bound(std::string_view label, const MountPosition& current, const MountPosition& target,
                             double max_offset_degrees, std::optional<double> resulting_dec_degrees = std::nullopt) {
    const double separation_degrees =
        angular_separation_arcsec(current.ra_hours * kPointingHoursToDegrees, current.dec_degrees,
                                  target.ra_hours * kPointingHoursToDegrees, target.dec_degrees) /
        3600.0;
    if (!(separation_degrees <= max_offset_degrees)) {
        throw AlpacaException(std::string(label) + ": the sync would move the pointing by " +
                                  detail::two_decimals(separation_degrees) + " degrees, more than the " +
                                  detail::two_decimals(max_offset_degrees) + " degree limit",
                              AlpacaError::InvalidValue);
    }
    if (resulting_dec_degrees && !(std::abs(*resulting_dec_degrees) <= 90.0)) {
        throw AlpacaException(std::string(label) + ": the sync would put Declination at " +
                                  detail::two_decimals(*resulting_dec_degrees) + " degrees, beyond +/-90",
                              AlpacaError::InvalidValue);
    }
}

// ── Relink stop ──────────────────────────────────────────────────────────────────────────────────────────────────

/**
 * The stop a relink owes (#2405, #2396 AB-9): a link lost while a GoTo or a MoveAxis was running leaves the mount
 * moving with nobody in control, so the next Connect sends the stop before any other command. The driver notes each
 * loss with whether it owned such a motion then, asks stop_owed() at Connect and calls stop_sent() once the stop went
 * out, or, where a check follows it, once the check has verified it. A Disconnect leaves it owed (decision 0009,
 * alternative E), and a failed stop is tried again at the next Connect. A driver that checks its stops also calls
 * owe() for each stop of a running session, so that a session which ends before the check has verified the stop leaves
 * it to the next Connect, and stop_sent() when the mount accepts a new GOTO, Park or FindHome, which that stop is not
 * for (#4029). Another command can end the check with no verdict, so the driver also gives each status poll to
 * note_poll(). Not thread-safe: the driver guards it with its state lock.
 */
class RelinkMotionStop {
public:
    void note_link_lost(bool goto_or_move_axis_active) {
        if (goto_or_move_axis_active) owe();
    }
    /// `sent_at`: when the stop went out; absent while none is known to have, and then no poll ends the record: a
    /// motion slower than the still tolerance reads as stopped (#3905). Each call starts the test of note_poll() again,
    /// so only polls after the last stop end the record.
    void owe(std::optional<MotionTime> sent_at = std::nullopt) {
        owed_ = true;
        went_out_ = sent_at.has_value();
        still_.restart(sent_at.value_or(MotionTime{}));
    }
    bool stop_owed() const { return owed_; }
    /// Owed, and no stop is known to have gone out: the motion runs on as it was.
    bool stop_unanswered() const { return owed_ && !went_out_; }
    void stop_sent() { owed_ = false; }

    /// One status poll, whose reads began at `began`. The record ends when the polls after the stop show the mount at
    /// rest, by the test of the stop check: no motion, and two still positions. `moving`: the mount's own flag.
    void note_poll(bool moving, const MountPosition& position, MotionTime began) {
        if (!owed_ || !went_out_) return;
        if (still_.feed(PositionReading{position, began}) && !moving) owed_ = false;
    }

private:
    bool owed_ = false;
    bool went_out_ = false;
    StillnessCheck still_{MotionTime{}};
};

}  // namespace alpacacore::util
