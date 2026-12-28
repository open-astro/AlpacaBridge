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

// The Jackery Explorer SafetyMonitor (decision 0028): unsafe below a battery charge threshold, with hysteresis,
// read over the power station's Bluetooth LE session (JackeryLink, shared with the unit's Switch). No class here:
// the driver lives in jackery_safetymonitor_driver.cpp.

#include <alpacacore/safetymonitor_driver.h>
#include <alpacacore/util/task_clock.h>
#include <alpacacore/util/test_seams.h>
#include <alpacacore/vendor/jackery/jackery_ble.h>
#include <alpacacore/vendor/jackery/jackery_config.h>
#include <alpacacore/vendor/jackery/jackery_protocol_wrapper.h>

#include <memory>
#include <optional>

namespace alpacacore::vendor::jackery {

/// Production: BlueZ through make_bluez_jackery_ble() and the real task clock. Throws AlpacaException(InvalidValue)
/// with jackery_config_refusal()'s text; touches no bus.
std::unique_ptr<SafetyMonitorDriver> create_jackery_safetymonitor(int device_number, const JackeryConfig& config);

/// As above over `make_ble` and `clock` (test seams, decisions 0015 and 0005). The clock must outlive the driver.
std::unique_ptr<SafetyMonitorDriver> create_jackery_safetymonitor(int device_number, const JackeryConfig& config,
                                                                  JackeryBleFactory make_ble, util::TaskClock& clock,
                                                                  JackeryLinkTiming timing = {});

/// Test seam: reads and clears the loss stamp (decision 0009 rule 3); nullopt when none was stamped. `driver` must
/// come from the factories above (std::bad_cast otherwise).
std::optional<util::TaskClock::clock::time_point> consume_link_lost_at_for_testing(SafetyMonitorDriver& driver);

/// Test seam: while paused the poll keeps its period and samples nothing, so the frame ages without a failed poll
/// (the contract sweep's stale-frame case). `driver` must come from the factories above (std::bad_cast otherwise).
void set_poll_paused_for_testing(SafetyMonitorDriver& driver, bool paused);

/// Test seams of the Jackery safety monitor (issue #3888).
struct JackerySafetyMonitorSeams {
    /// The thread a connect or disconnect task runs on. A spawn that holds the task before it runs lets a case queue a
    /// Disconnect against a Connect still in flight. Set it before the first connect or disconnect.
    util::TestSpawn connection_spawn;
};

/// The seams of a driver from the factories above, valid for its lifetime. Throws std::bad_cast on any other driver.
JackerySafetyMonitorSeams& seams_for_testing(SafetyMonitorDriver& driver);

}  // namespace alpacacore::vendor::jackery
