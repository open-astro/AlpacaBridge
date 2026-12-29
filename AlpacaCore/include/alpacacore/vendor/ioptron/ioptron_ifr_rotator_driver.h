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
#include <alpacacore/util/connection_resolver.h>
#include <alpacacore/util/task_clock.h>
#include <alpacacore/vendor/ioptron/ioptron_ifr_protocol_wrapper.h>

#include <functional>
#include <memory>
#include <optional>
#include <string>

namespace alpacacore::vendor::ioptron {

/**
 * @brief The rotator (CAA) half of an iOptron iFR focuser-rotator, on an explicit serial port.
 *
 * Shares the unit's one serial session with the focuser half (IfrLink). The firmware holds the Sync offset
 * itself (:RY, kept across power loss), so Position, MechanicalPosition and Sync all come from the device.
 *
 * @param model "ifr2", "ifr3" (default) or "ifr4": names the unit
 * @param clock TaskClock the status cache and the move hold run on (decision 0005)
 */
std::unique_ptr<RotatorDriver> create_ifr_rotator(int device_number, const std::string& serial_port,
                                                  const std::string& model = "ifr3",
                                                  util::TaskClock& clock = util::default_task_clock());

/// Port resolved at connect by @p resolver (#659); tests inject a fake's pty.
std::unique_ptr<RotatorDriver> create_ifr_rotator_deferred(int device_number,
                                                           util::ConnectionResolver<IfrConnectionConfig> resolver,
                                                           const std::string& model = "ifr3",
                                                           util::TaskClock& clock = util::default_task_clock());

/// Auto-detect by enumeration index (resolve_ifr_by_index() at connect).
std::unique_ptr<RotatorDriver> create_ifr_rotator_by_index(int device_number, int index = 0,
                                                           const std::string& model = "ifr3",
                                                           util::TaskClock& clock = util::default_task_clock());

/// Test hooks of the iFR rotator (issue #3913). Empty in production. None runs with the I/O lock or the state lock
/// held. Where the initiator lock is held, a hook may call Halt but not a Sync, a Reverse change or a move.
struct IfrRotatorHooks {
    /// On a sync() thread while a reversed unit is in the normal frame: after its :RR1# and before its :RY, with the
    /// initiator lock held.
    std::function<void()> sync_between_steps{};
    /// On a move's thread before it waits for the initiator lock, once a Halt or a Disconnect can cancel it.
    std::function<void()> move_before_lock{};
    /// On a move's thread after its angle is worked out and before its :RM asks for the wire, with the initiator lock
    /// held.
    std::function<void()> move_before_send{};
};

/// Test seam: replaces the rotator's hooks. Set them with no call in flight. `driver` must come from the factories
/// above (anything else throws std::bad_cast).
void set_ifr_rotator_hooks_for_testing(RotatorDriver& driver, IfrRotatorHooks hooks);

/// Test seam: reads and clears the rotator's loss stamp (decision 0009 rule 3); nullopt when no loss was stamped.
/// `driver` must come from the factories above (anything else throws std::bad_cast).
std::optional<util::TaskClock::clock::time_point> consume_ifr_rotator_link_lost_at_for_testing(RotatorDriver& driver);

}  // namespace alpacacore::vendor::ioptron
