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
#include <alpacacore/util/test_seams.h>
#include <alpacacore/vendor/ioptron/ioptron_ieaf_protocol_wrapper.h>

#include <memory>
#include <optional>
#include <string>

namespace alpacacore::vendor::ioptron {

/**
 * @brief Create an iOptron iEAF electronic focuser driver via serial port.
 *
 * Serial protocol at a fixed 115200 baud over the iEAF's built-in Prolific
 * PL2303 USB-serial bridge.
 *
 * @param device_number Alpaca device number
 * @param serial_port Serial port path (e.g., "/dev/ttyUSB0")
 * @param model "ieaf" (default) or "iafs2": sets the reported device name; the
 *              protocol is identical for both
 * @param clock TaskClock the status-cache age runs on (decision 0005): real by default, a FakeTaskClock in tests
 * @return Unique pointer to focuser driver
 */
std::unique_ptr<FocuserDriver> create_ieaf_focuser(int device_number, const std::string& serial_port,
                                                   const std::string& model = "ieaf",
                                                   util::TaskClock& clock = util::default_task_clock());

/// Port resolved at connect time by `resolver` (#659); the by-index factory
/// below wraps it, tests inject a fake's pty path. `model` names the unit as
/// create_ieaf_focuser() does; the resolver's config carries the port.
std::unique_ptr<FocuserDriver> create_ieaf_focuser_deferred(int device_number,
                                                            util::ConnectionResolver<IeafConnectionConfig> resolver,
                                                            const std::string& model = "ieaf",
                                                            util::TaskClock& clock = util::default_task_clock());

/// The serial scan behind create_ieaf_focuser_by_index(); throws when nothing answers. @p roots is where the scan
/// looks (enumerate_ieaf_ports()); tests point it at a fake tree.
IeafConnectionConfig resolve_ieaf_focuser_by_index(int focuser_index, const std::string& model,
                                                   const catalog::AttachedDeviceRoots& roots = {});

/**
 * @brief Create an iOptron iEAF / iAFS2/3 focuser driver by auto-detecting the serial port.
 *
 * Scans for Prolific PL2303-class USB-serial adapters and probes each with
 * the :DeviceInfo# handshake. The focuser_index selects which detected
 * focuser to use (0-based).
 *
 * @param device_number Alpaca device number
 * @param focuser_index 0-based index into the list of detected focusers
 * @param model "ieaf" (default) or "iafs2": sets the reported device name
 * @return Unique pointer to focuser driver
 *
 * Auto-detect by enumeration index. The scan runs at connect time, so
 * construction succeeds while the focuser is absent (#659).
 */
std::unique_ptr<FocuserDriver> create_ieaf_focuser_by_index(int device_number, int focuser_index = 0,
                                                            const std::string& model = "ieaf",
                                                            util::TaskClock& clock = util::default_task_clock());

/// The test seams of one iEAF driver, reached through ieaf_seams_for_testing(); empty in production.
struct IeafFocuserSeams {
    /// On a move()'s thread before its :FM asks for the wire, with no driver lock held (issue #3922).
    util::TestHook<void()> move_before_send;
};

/// The seams of a focuser from the factories above, valid for its lifetime. Throws std::bad_cast on any other driver.
IeafFocuserSeams& ieaf_seams_for_testing(FocuserDriver& driver);

/// Test seam: reads and clears the focuser's loss stamp (decision 0009 rule 3); nullopt when no loss was stamped.
/// `driver` must come from the factories above (anything else throws std::bad_cast).
std::optional<util::TaskClock::clock::time_point> consume_ieaf_link_lost_at_for_testing(FocuserDriver& driver);

}  // namespace alpacacore::vendor::ioptron
