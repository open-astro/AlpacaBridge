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
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/hold_window.h>

#include <atomic>
#include <chrono>
#include <string>

namespace alpacacore::util {

/// The longest SlewSettleTime a mount takes, in seconds. A client waits for Slewing false, so a longer value looks
/// like a slew that never ends; the longest slew the drivers allow (kMaxSlewDuration) is as long.
inline constexpr int kMaxSlewSettleSeconds = 300;

/// Refuses a SlewSettleTime outside 0 to kMaxSlewSettleSeconds with InvalidValue.
inline void check_slew_settle_time(int seconds) {
    if (seconds < 0 || seconds > kMaxSlewSettleSeconds) {
        throw AlpacaException(
            "Slew settle time must be between 0 and " + std::to_string(kMaxSlewSettleSeconds) + " seconds",
            AlpacaError::InvalidValue);
    }
}

/**
 * @brief SlewSettleTime and the settle time that follows a slew's landing (decision 0022 rule 6).
 *
 * ITelescopeV4: a slew is complete once the mount has landed and SlewSettleTime has passed, so Slewing reads
 * `<the mount moves> || settle.active(now)`.
 *
 * seconds() and set() are safe from any thread. The driver guards the window with its state lock and passes `now` from
 * its TaskClock, as for HoldWindow. The type never waits.
 */
class SlewSettle {
public:
    using mono = HoldWindow::mono;

    int seconds() const { return seconds_.load(); }
    void set(int seconds) { seconds_.store(seconds); }

    /// A coordinate slew landed: the settle time starts. A SlewSettleTime of 0 leaves the window closed.
    void landed(mono now) { window_.arm(now, std::chrono::seconds(seconds())); }

    bool active(mono now) const { return window_.active(now); }

    /// An abort, a motion command, a connect or a disconnect ends the settle time.
    void clear() { window_.clear(); }

private:
    std::atomic<int> seconds_{0};
    HoldWindow window_;
};

}  // namespace alpacacore::util
