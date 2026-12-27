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
#include <alpacacore/util/test_seams.h>
#include <alpacacore/vendor/primalucelab/primalucelab_protocol_wrapper.h>

#include <memory>
#include <optional>
#include <string>

namespace alpacacore::vendor::primalucelab {

/**
 * @brief The PrimaLuceLab ARCO rotator (MOT2), plugged into an ESATTO or SESTO SENSO 3, on that focuser's port.
 *
 * Shares the focuser's one serial session (PrimaLuceLink). The ARCO's own frame is never moved: Sync is a
 * driver-side offset kept in config/rotator_sync_offsets.json (decision 0008) and Reverse mirrors the angle in the
 * driver, as INDI does. Moves stay inside the ARCO's -180..+180 travel.
 *
 * @param clock TaskClock the status cache and the move holds run on (decision 0005)
 */
std::unique_ptr<RotatorDriver> create_primalucelab_rotator(int device_number, const std::string& serial_port,
                                                           util::TaskClock& clock = util::default_task_clock());

/// Port resolved at connect by @p resolver (#659); tests inject a fake's pty.
std::unique_ptr<RotatorDriver> create_primalucelab_rotator_deferred(
    int device_number, util::ConnectionResolver<PrimaLuceConnectionConfig> resolver,
    util::TaskClock& clock = util::default_task_clock());

/// Auto-detect by enumeration index (resolve_primalucelab_by_index() at connect).
std::unique_ptr<RotatorDriver> create_primalucelab_rotator_by_index(
    int device_number, int index = 0, util::TaskClock& clock = util::default_task_clock());

/// Test seams of the ARCO (issue #3922). Empty in production. None runs with the I/O lock or the state lock held. Where
/// the initiator lock is held, a hook may call Halt but not a Sync, a Reverse change or a move.
struct PrimaLuceRotatorSeams {
    /// On a sync() thread between the angle read and the new offset, with the initiator lock held.
    util::TestHook<void()> sync_before_apply;
    /// On a move's thread before it waits for the initiator lock, once a Halt or a Disconnect can cancel it.
    util::TestHook<void()> move_before_lock;
    /// On a move's thread after its angle is worked out and before its MOVE_ABS asks for the wire, with the initiator
    /// lock held.
    util::TestHook<void()> move_before_send;
    /// On a halt() thread once it has cancelled the moves not sent yet and before its MOT_STOP asks for the wire.
    util::TestHook<void()> halt_before_stop;
};

/// The seams of a rotator from the factories above, valid for its lifetime. Throws std::bad_cast on any other driver.
PrimaLuceRotatorSeams& seams_for_testing(RotatorDriver& driver);

/// Test seam: reads and clears the rotator's loss stamp (decision 0009 rule 3); nullopt when no loss was stamped.
/// `driver` must come from the factories above (anything else throws std::bad_cast).
std::optional<util::TaskClock::clock::time_point> consume_primalucelab_rotator_link_lost_at_for_testing(
    RotatorDriver& driver);

}  // namespace alpacacore::vendor::primalucelab
