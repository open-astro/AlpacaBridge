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

#include <alpacacore/rotator_driver.h>
#include <alpacacore/util/task_clock.h>
#include <alpacacore/util/test_seams.h>
#include <alpacacore/vendor/zwo/zwo_caa_sdk.h>

#include <memory>
#include <optional>

namespace alpacacore::vendor::zwo {

/**
 * @brief Create a ZWO CAA rotator driver by rotator ID.
 *
 * @param device_number Alpaca device number
 * @param rotator_id ZWO CAA SDK rotator ID
 * @return Unique pointer to rotator driver
 */
std::unique_ptr<RotatorDriver> create_zwo_caa_rotator(int device_number, int rotator_id);

/**
 * @brief Create a ZWO CAA rotator driver by rotator index (enumeration order).
 *
 * @param device_number Alpaca device number
 * @param rotator_index ZWO CAA SDK rotator index (0-based)
 * @return Unique pointer to rotator driver
 */
std::unique_ptr<RotatorDriver> create_zwo_caa_rotator_by_index(int device_number, int rotator_index);

/**
 * @brief Test seam: as create_zwo_caa_rotator(), over an injected CAA SDK and task clock.
 *
 * @p sdk must outlive the driver.
 */
std::unique_ptr<RotatorDriver> create_zwo_caa_rotator(int device_number, int rotator_id, ZWOCAASDK& sdk,
                                                      util::TaskClock& clock = util::default_task_clock());

/**
 * @brief Test seam: as create_zwo_caa_rotator_by_index(), over an injected CAA SDK and task clock.
 *
 * @p sdk must outlive the driver.
 */
std::unique_ptr<RotatorDriver> create_zwo_caa_rotator_by_index(int device_number, int rotator_index, ZWOCAASDK& sdk,
                                                               util::TaskClock& clock = util::default_task_clock());

/// Test seams of the CAA (issue #3922). Empty in production. None runs with the I/O lock or the state lock held. Where
/// the initiator lock is held, a hook may call Halt but not a Sync, a Reverse change or a move.
struct ZWOCAARotatorSeams {
    /// On a set_reverse() thread between the SDK's Reverse change and the drop of the cached frame, with the initiator
    /// lock held.
    util::TestHook<void()> reverse_before_invalidate;
    /// On a sync() thread between the angle read and the new offset, with the initiator lock held.
    util::TestHook<void()> sync_before_apply;
    /// On a move's thread before it waits for the initiator lock, once a Halt or a Disconnect can cancel it.
    util::TestHook<void()> move_before_lock;
    /// On a move's thread after its angle is read and before the SDK move asks for the I/O lock, with the initiator
    /// lock held.
    util::TestHook<void()> move_before_send;
};

/// The seams of a rotator from the factories above, valid for its lifetime. Throws std::bad_cast on any other driver.
ZWOCAARotatorSeams& seams_for_testing(RotatorDriver& driver);

/// Test seam: reads and clears the loss stamp (decision 0009 rule 3); nullopt when no loss was stamped. `driver` must
/// come from the factories above (anything else throws std::bad_cast).
std::optional<util::TaskClock::clock::time_point> consume_link_lost_at_for_testing(RotatorDriver& driver);

}  // namespace alpacacore::vendor::zwo
