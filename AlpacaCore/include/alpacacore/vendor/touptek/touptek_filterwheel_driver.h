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

#include <alpacacore/filterwheel_driver.h>
#include <alpacacore/util/task_clock.h>
#include <alpacacore/util/test_seams.h>

#include <memory>
#include <optional>
#include <string>

namespace alpacacore::vendor::touptek {

class ToupTekSDK;  // fault-injection seam (touptek_sdk_wrapper.h, issue #104)

/**
 * @brief Create a ToupTek AFW (Astro Filter Wheel) driver by enumeration index.
 *
 * Enumerates devices via Toupcam_EnumV2 and filters by TOUPCAM_FLAG_FILTERWHEEL.
 * Covers the standalone AFW-M models (5- and 7-slot); the slot count is read
 * from the wheel firmware at connect time.
 *
 * @param device_number Alpaca device number
 * @param wheel_index ToupTek SDK wheel index (0-based among filter-wheel devices)
 * @return Unique pointer to filter wheel driver
 */
std::unique_ptr<FilterWheelDriver> create_touptek_filterwheel_by_index(int device_number, int wheel_index);

/**
 * @brief Create a ToupTek AFW driver by SDK device id.
 *
 * @param device_number Alpaca device number
 * @param wheel_id Opaque id reported by Toupcam_EnumV2 (the same string used
 *                 for Toupcam_Open).
 * @return Unique pointer to filter wheel driver
 */
std::unique_ptr<FilterWheelDriver> create_touptek_filterwheel_by_id(int device_number, const std::string& wheel_id);

// Test seams: identical drivers wired to an injected SDK implementation.
std::unique_ptr<FilterWheelDriver> create_touptek_filterwheel_by_index(
    int device_number, int wheel_index, ToupTekSDK& sdk, util::TaskClock& clock = util::default_task_clock());
std::unique_ptr<FilterWheelDriver> create_touptek_filterwheel_by_id(
    int device_number, const std::string& wheel_id, ToupTekSDK& sdk,
    util::TaskClock& clock = util::default_task_clock());

/// Test seams of the AFW (issue #3888). Empty in production.
struct ToupTekFilterWheelSeams {
    /// On a set_position() thread after the move passed its checks under the state lock and before it waits for the
    /// I/O lock, with no driver lock held, so a case can land a disconnect in that window (#2892).
    util::TestHook<void()> move_io_wait;
    /// On a set_connected(false) thread right after the link word is closed and before the status cache is reset, with
    /// transition_mutex_ held and no other driver lock, so a case can hold the Disconnect there while a read from
    /// before it meets a stale fault (#3443).
    util::TestHook<void()> after_link_closed;
};

/// The seams of an AFW from the factories above, valid for its lifetime. Throws std::bad_cast on any other driver.
ToupTekFilterWheelSeams& seams_for_testing(FilterWheelDriver& driver);

/// Test seam (#3253): reads and clears the AFW's loss stamp (decision 0009 rule 3); a driver that is not a ToupTek AFW
/// is a bad_cast.
std::optional<util::TaskClock::clock::time_point> consume_link_lost_at_for_testing(FilterWheelDriver& driver);

}  // namespace alpacacore::vendor::touptek
