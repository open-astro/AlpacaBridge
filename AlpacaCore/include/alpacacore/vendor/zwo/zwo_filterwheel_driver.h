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
#include <alpacacore/vendor/zwo/zwo_efw_sdk.h>

#include <memory>
#include <optional>

namespace alpacacore::vendor::zwo {

/**
 * @brief Create a ZWO EFW filter wheel driver by wheel ID.
 *
 * @param device_number Alpaca device number
 * @param wheel_id ZWO EFW SDK wheel ID
 * @return Unique pointer to filter wheel driver
 */
std::unique_ptr<FilterWheelDriver> create_zwo_efw_filterwheel(int device_number, int wheel_id);

/**
 * @brief Create a ZWO EFW filter wheel driver by wheel index (enumeration order).
 *
 * @param device_number Alpaca device number
 * @param wheel_index ZWO EFW SDK wheel index (0-based)
 * @return Unique pointer to filter wheel driver
 */
std::unique_ptr<FilterWheelDriver> create_zwo_efw_filterwheel_by_index(int device_number, int wheel_index);

/**
 * @brief Test seam: as create_zwo_efw_filterwheel(), over an injected EFW SDK and task clock.
 *
 * @p sdk and @p clock must outlive the driver. @p clock is the TaskClock the Position cache age and its fault stamp
 * run on (decision 0005; the decision 0009 staleness bound): real by default, a FakeTaskClock in tests.
 */
std::unique_ptr<FilterWheelDriver> create_zwo_efw_filterwheel(int device_number, int wheel_id, ZWOEFWSDK& sdk,
                                                              util::TaskClock& clock = util::default_task_clock());

/**
 * @brief Test seam: as create_zwo_efw_filterwheel_by_index(), over an injected EFW SDK and task clock.
 *
 * @p sdk and @p clock must outlive the driver.
 */
std::unique_ptr<FilterWheelDriver> create_zwo_efw_filterwheel_by_index(
    int device_number, int wheel_index, ZWOEFWSDK& sdk, util::TaskClock& clock = util::default_task_clock());

/// Test seams of the EFW filter wheel (issue #3888). Empty in production.
struct ZwoFilterWheelSeams {
    /// In set_position(), on the calling thread, after the connection check and before the slot-count check, with no
    /// driver lock held, so a test can Disconnect in that window.
    util::TestHook<void()> after_connection_check;
};

/// The seams of a wheel from the factories above, valid for its lifetime. Throws std::bad_cast on any other driver.
ZwoFilterWheelSeams& seams_for_testing(FilterWheelDriver& driver);

/// Test seam: reads and clears the loss stamp (decision 0009 rule 3); nullopt when no loss was stamped. `driver` must
/// come from the factories above (anything else throws std::bad_cast).
std::optional<util::TaskClock::clock::time_point> consume_link_lost_at_for_testing(FilterWheelDriver& driver);

} // namespace alpacacore::vendor::zwo
