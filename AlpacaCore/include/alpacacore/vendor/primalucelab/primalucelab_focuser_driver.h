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
#include <alpacacore/vendor/primalucelab/primalucelab_protocol_wrapper.h>

#include <memory>
#include <optional>
#include <string>

namespace alpacacore::vendor::primalucelab {

/**
 * @brief A PrimaLuceLab ESATTO or SESTO SENSO 3 focuser (MOT1), on an explicit serial port.
 *
 * Shares the unit's one serial session with an ARCO rotator plugged into it (PrimaLuceLink): either device can
 * connect first, and the port closes when both have disconnected. The model comes from the unit (MODNAME), and
 * MaxStep from its last calibration (CAL_MAXPOS).
 *
 * @param clock TaskClock the status caches and the move hold run on (decision 0005)
 */
std::unique_ptr<FocuserDriver> create_primalucelab_focuser(int device_number, const std::string& serial_port,
                                                           util::TaskClock& clock = util::default_task_clock());

/// Port resolved at connect by @p resolver (#659); the by-index factory wraps it, tests inject a fake's pty.
std::unique_ptr<FocuserDriver> create_primalucelab_focuser_deferred(
    int device_number, util::ConnectionResolver<PrimaLuceConnectionConfig> resolver,
    util::TaskClock& clock = util::default_task_clock());

/// The serial scan behind both by-index factories: the @p index-th port answering as a PrimaLuceLab focuser.
/// Throws the operator-facing refusal when none does.
PrimaLuceConnectionConfig resolve_primalucelab_by_index(int index, const catalog::AttachedDeviceRoots& roots = {});

/// Auto-detect by enumeration index; the scan runs at connect, so construction succeeds with the unit absent.
std::unique_ptr<FocuserDriver> create_primalucelab_focuser_by_index(
    int device_number, int index = 0, util::TaskClock& clock = util::default_task_clock());

/// Test seam: reads and clears the focuser's loss stamp (decision 0009 rule 3); nullopt when no loss was stamped.
/// `driver` must come from the factories above (anything else throws std::bad_cast).
std::optional<util::TaskClock::clock::time_point> consume_primalucelab_focuser_link_lost_at_for_testing(
    FocuserDriver& driver);

/// Test seam: the hooks of @p driver's Move and Halt. Set them while no other thread uses the driver, which must come
/// from the factories above (anything else throws std::bad_cast).
void set_primalucelab_focuser_hooks_for_testing(FocuserDriver& driver, PrimaLuceMotionHooks hooks);

}  // namespace alpacacore::vendor::primalucelab
