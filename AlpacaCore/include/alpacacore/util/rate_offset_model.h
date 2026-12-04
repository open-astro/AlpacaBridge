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

#include <alpacacore/util/pointing.h>
#include <alpacacore/util/task_clock.h>

#include <algorithm>
#include <chrono>
#include <optional>

// The rate-offset position model (#2241, #2923; decision 0010): while a RightAscensionRate or DeclinationRate offset
// runs, a polled telescope serves RightAscension and Declination as an anchor plus the offsets times the time since it,
// not the frame, which is up to a poll period old. The core lives here; each driver keeps its own check for the states
// the model may run in, how a fresh frame moves the anchor, and the conversion of its offsets to the units below.
//
// Clock-free and lock-free, as util::HoldWindow: the caller passes the task-clock time and guards the model with its
// state lock (decision 0016). No I/O.

namespace alpacacore::util {

/// The offsets, in hours of RA and degrees of Dec per task-clock (SI) second. Each driver converts its own units.
struct RateOffsetRates {
    double ra_hours_per_second = 0.0;
    double dec_degrees_per_second = 0.0;
};

/// A position and the task-clock time it holds for.
struct RateOffsetAnchor {
    double ra_hours = 0.0;
    double dec_degrees = 0.0;
    TaskClock::clock::time_point at{};
};

/// The anchor plus the rates times the seconds from the anchor to `at` (none before it). RA wraps into [0, 24) hours
/// and Dec is clamped to +/-90 degrees.
inline RateOffsetAnchor rate_offset_position(const RateOffsetAnchor& anchor, const RateOffsetRates& rates,
                                             TaskClock::clock::time_point at) {
    const double seconds = std::max(0.0, std::chrono::duration<double>(at - anchor.at).count());
    return RateOffsetAnchor{wrap_hours(anchor.ra_hours + rates.ra_hours_per_second * seconds),
                            std::clamp(anchor.dec_degrees + rates.dec_degrees_per_second * seconds, -90.0, 90.0), at};
}

/// The anchor and the floor. The floor is the task-clock time of the model's last driver-side change (a re-anchor
/// before an offset changes, a sync, a drop): a frame sampled before it predates what the driver knows, so it neither
/// anchors nor drops the model.
class RateOffsetModel {
public:
    using TimePoint = TaskClock::clock::time_point;

    const std::optional<RateOffsetAnchor>& anchor() const { return anchor_; }

    /// The floor rule: true for a frame sampled before the model's last change.
    bool predates(TimePoint sampled_at) const { return sampled_at < floor_; }

    /// The anchor's position at `at` under `rates`, or nullopt while there is no anchor.
    std::optional<RateOffsetAnchor> position(const RateOffsetRates& rates, TimePoint at) const {
        if (!anchor_) return std::nullopt;
        return rate_offset_position(*anchor_, rates, at);
    }

    /// A measurement anchors the model; the floor stays.
    void anchor_on(const RateOffsetAnchor& measured) { anchor_ = measured; }

    /// A measurement in a state the model does not run in: no anchor; the floor stays.
    void stop() { anchor_.reset(); }

    /// Before the offsets change, or at a sync: the model holds `held` (the position the old offsets reached, or the
    /// synced one) from `now`, or has no anchor when the driver holds none. `now` becomes the floor.
    void reanchor(TimePoint now, const std::optional<RateOffsetAnchor>& held) {
        floor_ = now;
        if (held) {
            anchor_ = RateOffsetAnchor{held->ra_hours, held->dec_degrees, now};
        } else {
            anchor_.reset();
        }
    }

    /// A command that moves the mount on its own or turns Tracking: no anchor, and `now` becomes the floor, so only a
    /// frame sampled after the command anchors the model again.
    void drop(TimePoint now) {
        anchor_.reset();
        floor_ = now;
    }

    /// A Connect or Disconnect: no anchor and no floor.
    void reset() {
        anchor_.reset();
        floor_ = {};
    }

private:
    std::optional<RateOffsetAnchor> anchor_;
    TimePoint floor_{};
};

}  // namespace alpacacore::util
