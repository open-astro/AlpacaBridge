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

#include <array>
#include <atomic>
#include <cassert>
#include <cstddef>
#include <cstdint>

// The per-axis motion owner (#2263): one policy, on every mount, for what a new motion command does to the motion
// already running. A command owns only the axes it moves (CONTEXT.md, "Cancelled vs superseded"):
//
//   - a slew, Park or FindHome (MotionCommand::Slew) claims both axes and supersedes everything on them;
//   - a PulseGuide supersedes a pulse on its own axis and leaves the other axis alone. A pending or running
//     MoveAxis on the pulse axis blocks the pulse with InvalidOperation before any claim (#2503, #3305).
//     Drivers whose pulses take no claim use check_pulse_axis() for the same refusal;
//   - a PulseGuide while a slew, park or home runs is refused with InvalidOperation and claims nothing;
//   - a non-zero MoveAxis claims its own axis: it supersedes a pulse there, keeps one on the other axis, and
//     supersedes a slew, park or home, which own both axes;
//   - a stop (MoveAxis(axis, 0), AbortSlew, Halt, disconnect) claims nothing and cancels the bodies on its axes.
//
// Each axis has a util::OperationGeneration. A claim bumps the generation of every axis it takes and records it; a
// stop bumps the axis's cancel count. A body asks stop_reason() with its claim: Superseded once any of its axes has a
// newer claim, otherwise Cancelled once a stop reached one of its axes, otherwise None. Superseded wins (decision
// 0006 rule 6) and both reasons are sticky, because both counts only grow.
//
// A driver that cannot tell whether a stop succeeded keeps the jog until the wire outcome is known.
// An internal AxisUpdate orders single-axis writes without declaring manual motion.
//
// The owner runs no body and keeps no thread: a driver still runs its bodies in util::AsyncOperation slots and
// cancels or joins them as decision 0006 says. claim(), cancel() and finished() are called under the driver mutex_,
// before the command sets its flags (decision 0006 rule 3), which serialises them. stop_reason() reads atomics only,
// so a body may call it with or without that mutex; it re-checks under mutex_ before it touches hardware. No I/O,
// no lock of its own, no base class (decision 0013 rule 5).

namespace alpacacore::util {

/// The motion command families the policy knows. Slew stands for every command that moves both axes: the
/// equatorial and Alt/Az slews, Park and FindHome.
/// AxisUpdate orders internal single-axis writes (tracking or a stop) without starting a jog.
enum class MotionCommand : std::uint8_t { Slew, PulseGuide, MoveAxis, AxisUpdate };

/// What a claim took: its axes and, per axis, the generation and cancel count it saw. Handed back to the owner.
struct MotionClaim {
    std::uint8_t axes = 0;
    std::array<std::uint64_t, 2> generation{};
    std::array<std::uint64_t, 2> cancels{};
};

class MotionOwner {
public:
    /// Axis sets: bit 0 is the primary axis (RA or azimuth, MoveAxis axis 0), bit 1 the secondary (Dec or altitude).
    static constexpr std::uint8_t kPrimaryAxis = 1;
    static constexpr std::uint8_t kSecondaryAxis = 2;
    static constexpr std::uint8_t kBothAxes = kPrimaryAxis | kSecondaryAxis;

    /// The axes `command` claims. `axis` is the MoveAxis axis, or 0 (RA) / 1 (Dec) for a PulseGuide; a slew
    /// ignores it. Any other axis (ITelescopeV4's tertiary axis 2) claims none of the two, so it supersedes nothing.
    static constexpr std::uint8_t axes_of(MotionCommand command, int axis) {
        if (command == MotionCommand::Slew) {
            return kBothAxes;
        }
        if (axis == 0) {
            return kPrimaryAxis;
        }
        return axis == 1 ? kSecondaryAxis : std::uint8_t{0};
    }

    MotionOwner() = default;
    MotionOwner(const MotionOwner&) = delete;
    MotionOwner& operator=(const MotionOwner&) = delete;

    /// Refuse a pulse during a jog on its axis or a slew on both axes before changing any generation.
    /// Call under the driver mutex_. Claim a MoveAxis through JogStart::claim() instead.
    MotionClaim claim(MotionCommand command, int axis = 0,
                      const char* refused_text = "PulseGuide is not allowed while a slew, park or home is running") {
        assert(command != MotionCommand::MoveAxis && "A MoveAxis must claim through JogStart");
        if (command == MotionCommand::PulseGuide) {
            check_pulse_axis(axis);
            if (slew_running()) {
                throw AlpacaException(refused_text, AlpacaError::InvalidOperation);
            }
        }
        if (command == MotionCommand::Slew) {
            clear_jogs(kBothAxes);
            return claim_slew_keep_jogs();
        }
        return take(axes_of(command, axis));
    }

    // Claim under the driver mutex_ and confirm under that lock once sent.
    // A failed send can unwind with the lock released. Retire only this pending generation.
    class JogStart {
    public:
        JogStart() = default;
        JogStart(const JogStart&) = delete;
        JogStart& operator=(const JogStart&) = delete;

        MotionClaim claim(MotionOwner& owner, int axis) {
            assert(!owner_);
            claim_ = owner.take(axes_of(MotionCommand::MoveAxis, axis));
            if (claim_.axes != 0) {
                owner_ = &owner;
                axis_ = axis;
                owner.pending_[axis] = claim_.generation[axis];
            }
            return claim_;
        }

        void confirm() {
            if (retire()) {
                owner_->running_[axis_] = claim_;
            }
        }

        void abandon() { retire(); }

        ~JogStart() { abandon(); }

    private:
        bool retire() {
            auto expected = claim_.generation[axis_];
            return owner_ && owner_->pending_[axis_].compare_exchange_strong(expected, 0);
        }

        MotionOwner* owner_ = nullptr;
        MotionClaim claim_;
        int axis_ = 0;
    };

    // Firmware-run pulses and checks before a wire read must not advance a generation.
    void check_pulse_axis(int axis) const {
        if (jogging(axis)) {
            throw AlpacaException("PulseGuide is not allowed on an axis MoveAxis is moving",
                                  AlpacaError::InvalidOperation);
        }
    }

    bool jogging(int axis) const {
        return axes_of(MotionCommand::MoveAxis, axis) != 0 && (running_[axis].axes != 0 || pending_[axis] != 0);
    }

    // An on-wire jog may outlive a failed stop or end without cancelling a newer motion.
    void set_jogging(int axis, bool running) {
        assert(axis == 0 || axis == 1);
        if (axis != 0 && axis != 1) __builtin_unreachable();  // #3625: NDEBUG drops the assert; a return warns callers
        running_[axis] = running ? observe(axes_of(MotionCommand::MoveAxis, axis)) : MotionClaim{};
    }

    // A cap stops the confirmed jog, never a replacement start or a newer firmware operation.
    void cancel_jog(int axis) {
        assert(axis == 0 || axis == 1);
        if (axis != 0 && axis != 1) __builtin_unreachable();  // #3625: NDEBUG drops the assert; a return warns callers
        const auto& jog = running_[axis];
        if (jog.axes != 0 && stop_reason(jog) == StopReason::None) {
            cancels_[axis].bump();
        }
        running_[axis] = {};
    }

    // Some mounts start a firmware operation without stopping manual motion.
    MotionClaim claim_slew_keep_jogs() {
        slew_ = take(kBothAxes);
        slew_active_ = true;
        return slew_;
    }

    /// The stop path: cancels the bodies on `axes` (MoveAxis(axis, 0) its own axis; AbortSlew, Halt and
    /// disconnect kBothAxes). Claims nothing. Call under the driver mutex_.
    void cancel(std::uint8_t axes) {
        clear_jogs(axes);
        cancel_keep_jogs(axes);
    }

    void cancel_keep_jogs(std::uint8_t axes) {
        for (std::size_t i = 0; i < 2; ++i) {
            if (has(axes, i)) {
                cancels_[i].bump();
            }
        }
    }

    /// Why the body of `claim` should stop, or None while it still owns its axes and no stop reached them.
    StopReason stop_reason(const MotionClaim& claim) const {
        for (std::size_t i = 0; i < 2; ++i) {
            if (has(claim.axes, i) && generation_[i].current() != claim.generation[i]) {
                return StopReason::Superseded;
            }
        }
        for (std::size_t i = 0; i < 2; ++i) {
            if (has(claim.axes, i) && cancels_[i].current() != claim.cancels[i]) {
                return StopReason::Cancelled;
            }
        }
        return StopReason::None;
    }

    /// The current generation and cancel count of `axes`, claiming nothing: stop_reason() of it stays None until a
    /// newer claim or a stop reaches one of those axes. For a watcher that runs no motion of its own (the Sky-Watcher
    /// AbortSlew stop check, open-astro#2407). Call under the driver mutex_.
    MotionClaim observe(std::uint8_t axes) const {
        MotionClaim claim;
        claim.axes = axes;
        for (std::size_t i = 0; i < 2; ++i) {
            claim.generation[i] = generation_[i].current();
            claim.cancels[i] = cancels_[i].current();
        }
        return claim;
    }

    /// A slew, park or home body calls this when it ends, cancelled or not, so a PulseGuide is accepted again.
    /// A body that is no longer the newest slew changes nothing. Call under the driver mutex_.
    void finished(const MotionClaim& claim) {
        if (slew_active_ && claim.generation == slew_.generation) {
            slew_active_ = false;
        }
    }

    /// True while the newest slew, park or home has neither finished nor lost an axis to a newer claim. A cancelled
    /// one still runs until its body finishes. Call under the driver mutex_.
    bool slew_running() const { return slew_active_ && stop_reason(slew_) != StopReason::Superseded; }

    /// True while the newest slew, park or home drives its axes: as slew_running(), but false from the stop that
    /// cancels it, although its body still ends. Call under the driver mutex_.
    bool slew_owns_axes() const { return slew_active_ && stop_reason(slew_) == StopReason::None; }

private:
    MotionClaim take(std::uint8_t axes) {
        MotionClaim claim;
        claim.axes = axes;
        for (std::size_t i = 0; i < 2; ++i) {
            claim.generation[i] = has(axes, i) ? generation_[i].bump() : generation_[i].current();
            claim.cancels[i] = cancels_[i].current();
        }
        return claim;
    }

    void clear_jogs(std::uint8_t axes) {
        for (std::size_t i = 0; i < 2; ++i) {
            if (has(axes, i)) {
                pending_[i] = 0;
                running_[i] = {};
            }
        }
    }

    std::array<std::atomic<std::uint64_t>, 2> pending_{};
    // Only pending_ can change during unlocked unwinding. All reads and writes of running_ need the driver mutex_.
    std::array<MotionClaim, 2> running_{};

    static constexpr bool has(std::uint8_t axes, std::size_t i) { return (axes & (1U << i)) != 0; }

    std::array<OperationGeneration, 2> generation_;
    std::array<OperationGeneration, 2> cancels_;
    MotionClaim slew_;
    bool slew_active_ = false;
};

}  // namespace alpacacore::util
