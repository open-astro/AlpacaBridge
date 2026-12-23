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

#include <cstdint>

namespace alpacacore::util {

/**
 * What a client last wrote to an output of a device that streams its state in frames and acknowledges no write.
 *
 * The frame lags a write, so the written value is served until a frame shows what the device did with it; from then
 * on the frame is served, also where it differs from the write. The wrapper numbers the frames it lands.
 *
 * The first frame to land after a write may have begun before it, and so may every frame the device was already asked
 * for. The one after those began after the write: first_frame_after() names it.
 */
struct CommandedValue {
    double value = 0.0;
    std::uint64_t until_frame = 0;  // the first frame that shows what the device did with the write

    /// Whether @p value still stands for the output beside a cache that holds frame number @p landed.
    bool stands(std::uint64_t landed) const { return landed < until_frame; }

    /// The number of the first frame that surely began after a write sent when @p landed frames had landed and
    /// @p due more had been asked for before it. Read both after the write was sent: a frame that lands between an
    /// earlier read and the write would be counted as one that began after it.
    static std::uint64_t first_frame_after(std::uint64_t landed, std::uint64_t due = 0) { return landed + due + 2; }
};

}  // namespace alpacacore::util
