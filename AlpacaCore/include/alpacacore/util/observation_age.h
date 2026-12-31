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
#include <chrono>
#include <cmath>
#include <optional>

namespace alpacacore::util {

/**
 * The age of a reading from a weather feed that reports its own observation time (issues #3025 and #4327).
 *
 * The age counts from the observation time on the host clock. The fetch time stands in when the feed gives none, one
 * that does not fit system_clock, or one ahead of the host clock by up to kClockSkewS. An observation time further
 * ahead means that one of the two clocks is wrong. A feed that stopped serves that same time at every fetch, so its
 * age then counts on the task clock from the first fetch that saw it, and a host clock step does not disturb it. Once
 * the host clock has passed the observation time, the larger of the two ages counts.
 *
 * The caller passes both clocks' times. Not thread-safe: the driver guards it with its state lock. Keep one for the
 * life of the driver: a reconnect to the same observation does not make it new.
 */
class ObservationAge {
public:
    using wall = std::chrono::system_clock::time_point;
    using mono = TaskClock::clock::time_point;

    /// A lead over the host clock that two working clocks can have. It is taken for a fresh reading, as #3025 has it.
    static constexpr double kClockSkewS = 60.0;

    struct Stamp {
        double at_s = 0.0;               // on the host clock, seconds since the epoch
        std::optional<mono> first_seen;  // set when the observation time was ahead by more than kClockSkewS

        double age_s(wall now, mono task_now) const {
            const double age = epoch_seconds(now) - at_s;
            if (!first_seen) return age;
            return std::max(age, std::chrono::duration<double>(task_now - *first_seen).count());
        }
    };

    /// The stamp of a reply fetched now. `epoch_s` is its observation time, NaN when it has none.
    Stamp on_fetch(double epoch_s, wall now, mono task_now) {
        const double now_s = epoch_seconds(now);
        if (!(epoch_s > 0.0 && epoch_s < epoch_seconds(wall::max()))) return {now_s, std::nullopt};
        if (epoch_s != epoch_s_) {
            epoch_s_ = epoch_s;
            first_seen_ = task_now;
            ahead_ = false;
        }
        ahead_ = ahead_ || epoch_s - now_s > kClockSkewS;
        if (ahead_) return {std::trunc(epoch_s), first_seen_};
        return {epoch_s <= now_s ? std::trunc(epoch_s) : now_s, std::nullopt};
    }

private:
    static double epoch_seconds(wall t) { return std::chrono::duration<double>(t.time_since_epoch()).count(); }

    double epoch_s_ = 0.0;  // the last observation time, 0 for none yet
    mono first_seen_{};     // the first fetch that saw it
    bool ahead_ = false;    // a fetch saw it ahead by more than kClockSkewS
};

}  // namespace alpacacore::util
