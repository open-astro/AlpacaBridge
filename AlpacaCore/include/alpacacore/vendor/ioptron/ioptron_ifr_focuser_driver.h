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
#include <alpacacore/util/connection_resolver.h>
#include <alpacacore/util/task_clock.h>
#include <alpacacore/vendor/ioptron/ioptron_ifr_protocol_wrapper.h>

#include <functional>
#include <memory>
#include <optional>
#include <string>

namespace alpacacore::vendor::ioptron {

/**
 * @brief The focuser half of an iOptron iFR focuser-rotator, on an explicit serial port.
 *
 * Shares the unit's one serial session with the rotator half (IfrLink): either device can connect first, and
 * the port closes when both have disconnected.
 *
 * @param model "ifr2", "ifr3" (default) or "ifr4": names the unit and sets MaxStep
 * @param clock TaskClock the status cache and the move hold run on (decision 0005)
 */
std::unique_ptr<FocuserDriver> create_ifr_focuser(int device_number, const std::string& serial_port,
                                                  const std::string& model = "ifr3",
                                                  util::TaskClock& clock = util::default_task_clock());

/// Port resolved at connect by @p resolver (#659); the by-index factory wraps it, tests inject a fake's pty.
std::unique_ptr<FocuserDriver> create_ifr_focuser_deferred(int device_number,
                                                           util::ConnectionResolver<IfrConnectionConfig> resolver,
                                                           const std::string& model = "ifr3",
                                                           util::TaskClock& clock = util::default_task_clock());

/// The serial scan behind both by-index factories: the @p index-th port answering as an iFR. Throws the
/// operator-facing refusal when none does.
IfrConnectionConfig resolve_ifr_by_index(int index, const catalog::AttachedDeviceRoots& roots = {});

/// Auto-detect by enumeration index; the scan runs at connect, so construction succeeds with the unit absent.
std::unique_ptr<FocuserDriver> create_ifr_focuser_by_index(int device_number, int index = 0,
                                                           const std::string& model = "ifr3",
                                                           util::TaskClock& clock = util::default_task_clock());

/// Test hooks of the iFR focuser (issue #3922). Empty in production. None runs with the I/O lock or the state lock
/// held.
struct IfrFocuserHooks {
    /// On a move's thread before it waits for the initiator lock, once a Halt or a Disconnect can cancel it.
    std::function<void()> move_before_lock{};
    /// On a move's thread before its :FM asks for the wire, with the initiator lock held: a hook may call Halt but not
    /// a move.
    std::function<void()> move_before_send{};
};

/// Test seam: replaces the focuser's hooks. Set them with no call in flight. `driver` must come from the factories
/// above (anything else throws std::bad_cast).
void set_ifr_focuser_hooks_for_testing(FocuserDriver& driver, IfrFocuserHooks hooks);

/// Test seam: reads and clears the focuser's loss stamp (decision 0009 rule 3); nullopt when no loss was stamped.
/// `driver` must come from the factories above (anything else throws std::bad_cast).
std::optional<util::TaskClock::clock::time_point> consume_ifr_focuser_link_lost_at_for_testing(FocuserDriver& driver);

}  // namespace alpacacore::vendor::ioptron
