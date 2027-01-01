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

#include <alpacacore/focuser_driver.h>
#include <alpacacore/util/task_clock.h>
#include <alpacacore/util/test_seams.h>
#include <alpacacore/vendor/zwo/zwo_eaf_sdk.h>

#include <memory>
#include <optional>

namespace alpacacore::vendor::zwo {

/**
 * @brief Create a ZWO EAF focuser driver by focuser ID.
 *
 * @param device_number Alpaca device number
 * @param focuser_id ZWO EAF SDK focuser ID
 * @param max_step Optional max step to write to the unit at connect (see the driver); unset leaves the stored value
 * @return Unique pointer to focuser driver
 */
std::unique_ptr<FocuserDriver> create_zwo_eaf_focuser(int device_number, int focuser_id,
                                                      std::optional<int> max_step = std::nullopt);

/**
 * @brief Create a ZWO EAF focuser driver by focuser index (enumeration order).
 *
 * @param device_number Alpaca device number
 * @param focuser_index ZWO EAF SDK focuser index (0-based)
 * @param max_step As for create_zwo_eaf_focuser()
 * @return Unique pointer to focuser driver
 */
std::unique_ptr<FocuserDriver> create_zwo_eaf_focuser_by_index(int device_number, int focuser_index,
                                                               std::optional<int> max_step = std::nullopt);

/**
 * @brief Test seam: as create_zwo_eaf_focuser(), over an injected EAF SDK and task clock.
 *
 * @p sdk and @p clock must outlive the driver. @p clock is the TaskClock the status-cache age and its fault stamp
 * run on (decision 0005; the decision 0009 staleness bound): real by default, a FakeTaskClock in tests.
 */
std::unique_ptr<FocuserDriver> create_zwo_eaf_focuser(int device_number, int focuser_id, ZWOEAFSDK& sdk,
                                                      std::optional<int> max_step = std::nullopt,
                                                      util::TaskClock& clock = util::default_task_clock());

/**
 * @brief Test seam: as create_zwo_eaf_focuser_by_index(), over an injected EAF SDK and task clock.
 *
 * @p sdk and @p clock must outlive the driver (see the id overload for @p clock).
 */
std::unique_ptr<FocuserDriver> create_zwo_eaf_focuser_by_index(int device_number, int focuser_index, ZWOEAFSDK& sdk,
                                                               std::optional<int> max_step = std::nullopt,
                                                               util::TaskClock& clock = util::default_task_clock());

/// Test seams of the EAF (issue #3922). Empty in production.
struct ZWOEAFFocuserSeams {
    /// On a move's thread before the SDK move asks for the I/O lock, with no driver lock held.
    util::TestHook<void()> move_before_send;
};

/// The seams of a focuser from the factories above, valid for its lifetime. Throws std::bad_cast on any other driver.
ZWOEAFFocuserSeams& seams_for_testing(FocuserDriver& driver);

/// Test seam: reads and clears the loss stamp (decision 0009 rule 3); nullopt when no loss was stamped. `driver` must
/// come from the factories above (anything else throws std::bad_cast).
std::optional<util::TaskClock::clock::time_point> consume_link_lost_at_for_testing(FocuserDriver& driver);

} // namespace alpacacore::vendor::zwo
